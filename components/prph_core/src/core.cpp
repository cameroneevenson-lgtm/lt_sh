#include "prph/core.h"

#include <cmath>
#include <cstring>
#include <limits>
#include <new>

#include "prph/effects.h"
#include "prph/output.h"
#include "prph_constants.h"
#include "prph_mic_curve.h"

namespace prph {

namespace {

static_assert(kMaxGroove >= kGrooveMaxPlaces, "Features.groove must hold every groove place");

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

// A fresh object in place (no temporary on the stack: some of these are kilobytes). Every type here is trivially
// destructible or owns nothing, so the old one is simply overwritten.
template <class T, class... A>
void renew(T& x, A... args) {
    ::new (static_cast<void*>(&x)) T(args...);
}

}  // namespace

bool Core::init(const Config& cfg, Buffers& buf) {
    const int rate = static_cast<int>(cfg.sample_rate);
    const int leds = cfg.n_leds[0] + cfg.n_leds[1];
    if (cfg.analysis_hz < 1 || cfg.analysis_hz > 50 || rate % cfg.analysis_hz != 0 || cfg.draw_fps < cfg.analysis_hz ||
        cfg.draw_fps % cfg.analysis_hz != 0 || cfg.n_virtual < 1 || cfg.n_virtual > kMaxVirtual || cfg.n_leds[0] < 0 ||
        cfg.n_leds[1] < 0 || leds < 1 || leds > kMaxLeds) {
        buf_ = nullptr;
        return false;
    }
    cfg_ = cfg;
    auto_gain_.reset(cfg.auto_gain_target_db);  // power-up: the calibrated gain, nothing learned
    buf_ = ::new (static_cast<void*>(&buf)) Buffers();
    hop_ = rate / cfg.analysis_hz;  // the profile's rate // analysis_hz
    n_leds_ = leds;
    dt_ = 1.0f / static_cast<float>(cfg.analysis_hz);

    output::make_gamma_table(cfg.gamma, buf_->gamma_table);
    effects::init_tables();
    // the bank (its design checks the rate); the curve at its bin centres and the gain go into its readout
    if (!bank_.init(rate, nullptr, cfg.gain)) {
        buf_ = nullptr;
        return false;
    }
    if (cfg.mic_curve) {
        float curve[kResMaxBins];  // the bin centres, then (in place: element by element) the curve at them
        for (int k = 0; k < bank_.n_bins(); ++k) curve[k] = res_bin_hz(k);
        mic_curve_at(MIC_CURVE_BANDS, MIC_BANDS, MIC_BAND_LO_HZ, MIC_BAND_HI_HZ, curve, bank_.n_bins(), curve);
        bank_.set_readout(curve, cfg.gain);
    }

    // The silence gate's floor: MIC_FLOOR_DB is the averaged power per band of a 4096-point Hann spectrum normalised so a
    // full-scale sine reads 0 dB (tools/mic_calibrate.py band_power_db, at the device's rate), i.e. per bin of noise
    // bandwidth 1.5 rate / 4096 Hz. Noise in a bank bin is in proportion to its own bandwidth (Resonators::enbw_hz, the
    // response being 1 at the centre), so bin k's floor is its band's x enbw_k / (1.5 rate / 4096), in the units
    // gate_measure sums (4 x raw_power: a sine reads A^2 in both).
    gate_floor_sum_ = 0.0f;
    const float log_span = std::log(MIC_BAND_HI_HZ / MIC_BAND_LO_HZ);
    const double cal_bw = 1.5 * static_cast<double>(cfg.sample_rate) / 4096.0;
    for (int k = 0; k < kResBins; ++k) {
        const float hz = res_bin_hz(k);
        gate_floor_[k] = 0.0f;
        if (hz < MIC_BAND_LO_HZ || hz >= MIC_BAND_HI_HZ) continue;
        int band = static_cast<int>(std::floor(static_cast<float>(MIC_BANDS) * std::log(hz / MIC_BAND_LO_HZ) / log_span));
        band = band < 0 ? 0 : (band >= MIC_BANDS ? MIC_BANDS - 1 : band);
        gate_floor_[k] = static_cast<float>(std::pow(10.0, static_cast<double>(MIC_FLOOR_DB[band]) / 10.0) *
                                            bank_.enbw_hz(k) / cal_bw);
        gate_floor_sum_ += gate_floor_[k];
    }
    restart();
    return true;
}

void Core::restart() {
    if (buf_ == nullptr) return;
    const float rate = cfg_.sample_rate;
    const float frame_s = dt_;

    analyzer_.init(rate);
    onsets_.init(rate);
    timbre_.init(rate, frame_s, 0, timbre_history_, sizeof timbre_history_ / sizeof(float));
    timbre_out_ = TimbreFrame{};
    kalman_.init();
    tempo_.init(&kalman_);
    harmony_.init();
    renew(entrance_);
    renew(tail_);
    renew(song_end_);
    renew(rise_);
    renew(swing_);
    renew(mood_);
    renew(sections_);
    events_.init(static_cast<int>(rate));
    prev_fed_open_ = !cfg_.silence_gate;
    melody_.init(frame_s);
    contrast_.init(rate);
    bank_.restart();
    spec_ = ResSpectrum{};

    gate_open_ = false;
    gate_quiet_s_ = 0.0f;
    gate_db_ = -std::numeric_limits<float>::infinity();

    analyses_ = 0;
    show_epoch_ = 0;
    draw_epoch_ = 0;
    probe_ = Probe{};

    // the draw side, as EspShow builds it: EffectState(draw_fps), a fresh limiter and dither, Interpolator(frame_s,
    // 1 / draw_fps)
    Buffers& b = *buf_;
    renew(b.effects);
    b.effects.draw_fps = cfg_.draw_fps;
    b.dither.reset();
    renew(b.limiter);
    b.limiter.max_ma = cfg_.max_ma;
    b.limiter.ma_per_led = cfg_.ma_per_led;
    b.limiter.idle_ma_per_led = cfg_.idle_ma_per_led;
    renew(interp_, frame_s, 1.0f / static_cast<float>(cfg_.draw_fps));
}

// One timed stage: the clock's microseconds since `since` go into the stage's numbers; returns the new reading.
int64_t Core::lap(Stage s, int64_t since) {
    const int64_t now = clock_();
    StageTime& st = profile_.stage[s];
    const int64_t d = now - since;
    st.last = d;
    if (d > st.max) st.max = d;
    st.sum += d;
    ++st.count;
    return now;
}

void Core::set_gain(float gain) {
    if (!(gain > 0.0f)) return;
    cfg_.gain = gain;
    bank_.set_gain(cfg_.auto_gain ? gain * db_to_gain(auto_gain_.applied_db()) : gain);
}

// The raw samples into the bank (the gain and the curve are its readout's; the gate reads its raw powers).
void Core::feed(const float* samples, size_t n) {
    if (buf_ == nullptr) return;
    const int64_t start = clock_ != nullptr ? clock_() : 0;
    const int64_t t = clock_ != nullptr ? clock_() : 0;
    bank_.feed(samples, n);
    if (clock_ != nullptr) {
        lap(kStFeedBank, t);
        lap(kStFeedTotal, start);
    }
}

// The silence gate: the bank's raw power over the calibrated bins against the room floor's, in dB (after its read).
void Core::gate_measure() {
    float power = 0.0f;
    for (int k = 0; k < kResBins; ++k)
        if (gate_floor_[k] > 0.0f) power += 4.0f * bank_.raw_power(k);
    gate_db_ = gate_floor_sum_ > 0.0f ? 10.0f * std::log10(power / gate_floor_sum_ + 1e-30f) : 0.0f;
    if (gate_db_ >= kGateOpenDb) {
        gate_open_ = true;
        gate_quiet_s_ = 0.0f;
    } else if (gate_open_) {
        gate_quiet_s_ = gate_db_ < kGateCloseDb ? gate_quiet_s_ + dt_ : 0.0f;
        if (gate_quiet_s_ >= kGateHoldS) gate_open_ = false;
    }
}

void Core::rebase_analysis_clock() {
    onsets_.rebase(kRebaseS);
    tempo_.rebase(kRebaseS);
    kalman_.rebase_time(kRebaseS);
}

void Core::rebase_show_clock() { ++show_epoch_; }

void Core::analyse(Features& out) {
    if (buf_ == nullptr) return;
    const float dt = dt_;
    const double dt_d = 1.0 / static_cast<double>(cfg_.analysis_hz);  // the Python's dt, for the float64 clocks
    const bool timed = clock_ != nullptr;
    const int64_t start = timed ? clock_() : 0;
    int64_t lt = timed ? clock_() : 0;
    if (onsets_.now() >= 2.0f * kRebaseS) rebase_analysis_clock();

    // WledShow._steps / EspShow.analyse: the bank's readout, the Analyzer, then Listener.step on the readout
    bank_.read(spec_);
    if (timed) lt = lap(kStBankRead, lt);
    const bool fed_open = !cfg_.silence_gate || gate_open_;  // the gate as it stood when this hop came in
    if (cfg_.silence_gate) gate_measure();                   // this hop's decision, for the next
    if (!fed_open) {    // behind a closed gate: a silent readout, the bank still running on the room
        for (int k = 0; k < kResBins; ++k) {
            spec_.mag[k] = 0.0f;
            spec_.ifreq[k] = kNaN;
        }
        for (int k = 0; k < spec_.n_air; ++k) spec_.air[k] = 0.0f;
        for (int s = 0; s < spec_.n_sub; ++s)
            for (float& v : spec_.sub[s]) v = 0.0f;
        spec_.rms_db = -180.0f;
    }
    if (timed) lt = lap(kStGate, lt);
    analyzer_.step(spec_, dt);           // the levels and beat from the readout
    const float rms_db = spec_.rms_db;   // the gates, Entrance, Rise and Mood
    if (timed) lt = lap(kStAnalyzer, lt);

    // the silence gate's open edge (device only): the first hop fed with it open reads real levels against a zeroed history
    if (fed_open && !prev_fed_open_) events_.drop_history();
    prev_fed_open_ = fed_open;
    events_.step(spec_, dt);             // before the onsets: they are its strikes (M4)
    if (timed) lt = lap(kStEvents, lt);
    const float onset = onsets_.step(spec_, events_, dt_d);
    if (timed) lt = lap(kStOnsets, lt);
    TimbreFrame& tf = timbre_out_;
    timbre_.step(spec_, dt, tf);
    if (timed) lt = lap(kStTimbre, lt);
    const bool heard = onset > 0.0f;
    tempo_.step(onset, onsets_.now(), heard, heard ? onsets_.last_time() : 0.0f, heard ? onsets_.rise() : kNaN);
    // the groove is the Kalman clock's, run inside tempo_.step
    if (timed) lt = lap(kStTempo, lt);
    tempo_.bar_step(events_, onsets_.now(), dt);   // the bar meter, one frame after the clock, as the Python Listener
    if (timed) lt = lap(kStBar, lt);
    // colour only: the harmony is told about silence itself (tempo.py's Listener does the same)
    static const float kNoChroma[12] = {};
    const float* chroma = rms_db >= tempo::LOUD_FLOOR_DB ? tf.chroma_now : kNoChroma;
    const Harmony harmony = harmony_.step(chroma, tf.tonal, dt);
    if (timed) lt = lap(kStHarmony, lt);
    if (entrance_.step(rms_db, dt_d)) mood_.hit = 1.0f;  // whatever the onsets made of it
    const float tail = tail_.step(spec_, dt);           // the recording's reverb (GLOW_TAIL_LANDING_PLAN 1.5's order) ...
    const float landing = song_end_.step(rms_db, dt_d); // ... and the soft landing after the song ends
    const float rise = rise_.step(rms_db, dt_d);        // the music standing over the song's own last ~15 s
    swing_.step(rms_db, dt_d);                          // where the music sits right now, -1 (quiet) .. 1 (loud)
    // device only: the gain follows the music's median level (the next hop reads with it); music = fed and a known tempo
    if (cfg_.auto_gain && auto_gain_.step(rms_db, fed_open && tempo_.confidence() >= tempo::TEMPO_CONF_MIN, dt))
        bank_.set_gain(cfg_.gain * db_to_gain(auto_gain_.applied_db()));
    float strongest = 0.0f;                             // max((e.strength for e in events if e.ring_s == 0.0), default=0.0)
    for (int i = 0; i < events_.n_events(); ++i)
        if (events_.event(i).ring_s == 0.0f && events_.event(i).strength > strongest) strongest = events_.event(i).strength;
    const float mood = mood_.step(rms_db, onset, tempo_.bpm(), tempo_.confidence(), dt_d, strongest, entrance_.level,
                                  tf.perc_share, onsets_.breadth(), rise);
    if (timed) lt = lap(kStEntranceMood, lt);

    // the melody on the bank's readout
    const Lead lead = melody_.step(spec_, dt);
    if (timed) lt = lap(kStMelody, lt);
    contrast_.step(spec_, dt);
    if (timed) lt = lap(kStContrast, lt);
    // the section memory last: it reads this hop's harmony and bar (tempo.py's Listener steps it after the mood)
    const SectionRecall section = sections_.step(harmony, rms_db, tf.centroid, tempo_.bar_phase(), tempo_.bar_sure(),
                                                 tempo_.bpm(), dt);
    if (timed) lt = lap(kStSections, lt);

    // the show time of this analysis: k0 / draw_fps (k0 = its first draw) = analyses / analysis_hz, the same double
    double t = static_cast<double>(analyses_) / static_cast<double>(cfg_.analysis_hz);
    while (t - static_cast<double>(show_epoch_) * kShowRebaseS >= 2.0 * kShowRebaseS) ++show_epoch_;
    t -= static_cast<double>(show_epoch_) * kShowRebaseS;
    ++analyses_;

    // strip_features(analyzer, heard, t, lift), then EspShow's (and WledShow._drawn's) options
    Features f;
    for (int i = 0; i < 3; ++i) {
        f.levels[i] = tf.levels[i];
        f.lift[i] = contrast_.lift()[i];
        f.pulse[i] = tf.pulse[i];
    }
    f.beat = analyzer_.beat();
    f.hit = mood_.hit;
    f.mood = mood;
    f.bpm = tempo_.bpm();
    f.confidence = tempo_.confidence();
    f.phase = tempo_.phase();
    f.phase_sure = tempo_.phase_sure();
    f.bar_phase = tempo_.bar_phase();
    f.bar_beats = tempo_.bar_beats();
    f.bar_sure = tempo_.bar_sure();
    f.t = static_cast<float>(t);
    f.n_events = events_.n_events();
    for (int i = 0; i < f.n_events; ++i) f.events[i] = events_.event(i);
    f.entrance = entrance_.level;
    f.perc_share = tf.perc_share;
    f.centroid = tf.centroid;
    const ColourTurns turns = colour_turns(harmony);
    f.key_turn = turns.key_turn;
    f.key_conf = turns.key_conf;
    f.chord_turn = turns.chord_turn;
    const ModeShade shade = mode_shade(harmony);   // ... and how minor
    f.key_minor = shade.key_minor;
    f.chord_minor = shade.chord_minor;
    f.n_groove = kalman_.n_groove();
    for (int i = 0; i < f.n_groove; ++i)
        for (int c = 0; c < 3; ++c) f.groove[i][c] = kalman_.groove()[i][c];
    f.melody_weight = lead.weight;
    f.melody_note = lead.note;
    f.melody_bend = lead.bend;
    f.rise = rise_.rise;
    // the five show features (docs/GLOW_TAIL_LANDING_PLAN.md 1.1): WledShow._drawn's two from the Lead, the four meters'
    f.melody_vibrato = lead.vibrato;
    f.melody_sustain = lead.sustain;
    f.tail = tail;
    f.landing = landing;
    f.section_turn = section.turn;
    f.section_weight = section.weight;
    f.swing = swing_.swing;
    out = f;

    Probe& p = probe_;
    p.flux = onsets_.flux();
    p.rise = onsets_.rise();
    p.rms_db = rms_db;
    p.density = mood_.density;
    for (int i = 0; i < 12; ++i) p.chroma_now[i] = tf.chroma_now[i];
    p.harmony = harmony;
    p.n_events = kalman_.state().n_events;
    for (int i = 0; i < p.n_events; ++i) p.events[i] = kalman_.state().events[i];
    p.melody_pitch = melody_.pitch();
    p.melody_notes = melody_.notes();
    if (timed) {
        lap(kStFeatures, lt);
        lap(kStAnalyseTotal, start);
    }
}

const char* Core::stage_name(int stage) {
    static const char* const kNames[kStageCount] = {
        "feed bank", "feed total", "bank read", "gate",   "analyzer", "onsets",   "timbre",   "tempo",
        "harmony",   "entrance+mood", "events", "bar",    "melody",   "contrast", "sections", "features", "analyse total"};
    return stage >= 0 && stage < kStageCount ? kNames[stage] : "?";
}

void Core::push(const Features& f) {
    if (buf_ == nullptr) return;
    while (draw_epoch_ < show_epoch_) {  // the analysis side rebased its show time: the draw side's clock follows
        interp_.rebase(static_cast<float>(kShowRebaseS));
        effects::rebase(buf_->effects, static_cast<float>(kShowRebaseS));
        ++draw_epoch_;
    }
    interp_.push(f.t, f);
}

void Core::render(double t, uint8_t* grb) {
    if (buf_ == nullptr) return;
    Buffers& b = *buf_;
    const float at = static_cast<float>(t - static_cast<double>(draw_epoch_) * kShowRebaseS);
    if (!interp_.at(at, drawn_)) {  // before the first analysis: black
        std::memset(grb, 0, static_cast<size_t>(n_leds_) * 3u);
        return;
    }
    effects::render(drawn_, cfg_.n_virtual, b.effects, b.rgb);
    output::finish(b.rgb, cfg_.n_virtual, n_leds_, b.gamma_table, cfg_.brightness, b.dither, b.limiter,
                   1.0f / static_cast<float>(cfg_.draw_fps), b.work, grb);
}

}  // namespace prph
