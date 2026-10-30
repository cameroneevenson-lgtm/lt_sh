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
static_assert(kMaxTicks >= kTicksMaxBands, "Features.ticks must hold one tick per band");
static_assert(kAnalyzerWindow <= 2 * kBins2048 && kPitchWindow <= 2 * kBins2048, "the in-place FFTs run in Buffers.fft_out");
static_assert(kWideWindow <= static_cast<int>(sizeof(Buffers::frame) / sizeof(float)), "Buffers.frame holds the wide window");

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr int kFeedChunk = 256;  // feed() scales the samples through a stack block of this many floats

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
        cfg.n_leds[1] < 0 || leds < 1 || leds > kMaxLeds || cfg.wide_window != kWideWindow || cfg.timbre_bands < 1 ||
        cfg.timbre_bands > kTimbreMaxBands || (cfg.melody_glow_colour && !PRPH_GLOW_COLOUR) ||
        !(cfg.spark_width >= 0.2f && cfg.spark_width <= 2.0f)) {
        buf_ = nullptr;
        return false;
    }
    cfg_ = cfg;
    buf_ = ::new (static_cast<void*>(&buf)) Buffers();
    hop_ = rate / cfg.analysis_hz;  // the profile's rate // analysis_hz
    n_leds_ = leds;
    dt_ = 1.0f / static_cast<float>(cfg.analysis_hz);

    output::make_gamma_table(cfg.gamma, buf_->gamma_table);
    effects::init_tables();
    if (cfg.mic_curve) {
        build_mic_curve_bins(MIC_CURVE_BANDS, MIC_BANDS, MIC_BAND_LO_HZ, MIC_BAND_HI_HZ, kAnalyzerWindow, cfg.sample_rate,
                             curve1024_);
        build_mic_curve_bins(MIC_CURVE_BANDS, MIC_BANDS, MIC_BAND_LO_HZ, MIC_BAND_HI_HZ, kPitchWindow, cfg.sample_rate,
                             curve2048_);
        build_mic_curve_bins(MIC_CURVE_BANDS, MIC_BANDS, MIC_BAND_LO_HZ, MIC_BAND_HI_HZ, kWideWindow, cfg.sample_rate,
                             curve512_);
    }

    // The silence gate's floor: MIC_FLOOR_DB is the averaged power per band of a 4096-point Hann spectrum normalised so a
    // full-scale sine reads 0 dB (tools/mic_calibrate.py band_power_db). Noise reads 4096 / 1024 = 4 times that per bin
    // of a 1024-point one under the same normalisation (a sine reads the same), so each bin's floor is 4 x its band's.
    gate_floor_sum_ = 0.0f;
    const float log_span = std::log(MIC_BAND_HI_HZ / MIC_BAND_LO_HZ);
    for (int k = 0; k < kAnalyzerBins; ++k) {
        const float hz = static_cast<float>(k) * cfg.sample_rate / static_cast<float>(kAnalyzerWindow);
        gate_floor_[k] = 0.0f;
        if (hz < MIC_BAND_LO_HZ || hz >= MIC_BAND_HI_HZ) continue;
        int band = static_cast<int>(std::floor(static_cast<float>(MIC_BANDS) * std::log(hz / MIC_BAND_LO_HZ) / log_span));
        band = band < 0 ? 0 : (band >= MIC_BANDS ? MIC_BANDS - 1 : band);
        gate_floor_[k] = 4.0f * std::pow(10.0f, MIC_FLOOR_DB[band] / 10.0f);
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
    analyzer_.set_curve(cfg_.mic_curve ? curve1024_ : nullptr);
    onsets_.init(rate, kAnalyzerWindow);
    timbre_.init(rate, frame_s, 0, cfg_.timbre_bands, timbre_history_, sizeof timbre_history_ / sizeof(float));
    timbre_out_ = TimbreFrame{};
    kalman_.init();
    tempo_.init(&kalman_, cfg_.beat_blend);
    bars_.reset();
    blend_.init();
    busy_.init(static_cast<int>(rate), kAnalyzerWindow);
    sway_.init();
    ticks_.init(rate);
    harmony_.init();
    renew(entrance_);
    renew(mood_);
    crash_.init(rate);
    pitch_.init();
    pitch_.set_curve(cfg_.mic_curve ? curve2048_ : nullptr);
    walk_.init(rate, frame_s);
    melody_.init(rate, frame_s);
    wide_.init(rate);
    wide_.set_curve(cfg_.mic_curve ? curve512_ : nullptr);
    wide_found_ = false;
    contrast_.init(rate);

    std::memset(gate_buf_, 0, sizeof gate_buf_);
    gate_head_ = 0;
    gate_open_ = false;
    gate_quiet_s_ = 0.0f;
    gate_db_ = -std::numeric_limits<float>::infinity();

    analyses_ = 0;
    show_epoch_ = 0;
    draw_epoch_ = 0;
    probe_ = Probe{};

    // the draw side, as EspShow builds it: EffectState(draw_fps, inertia, interlace=inertia), a fresh limiter and dither,
    // Interpolator(frame_s, 1 / draw_fps)
    Buffers& b = *buf_;
    renew(b.effects);
    b.effects.draw_fps = cfg_.draw_fps;
    b.effects.inertia = cfg_.inertia;
    b.effects.interlace = cfg_.inertia;
    b.effects.glow_colour = cfg_.melody_glow_colour;
    b.effects.white_soft = cfg_.white_soft;
    b.effects.spark_width = cfg_.spark_width;
    b.effects.colour_hits = cfg_.colour_hits;
    b.effects.clear_hits = cfg_.clear_hits;
    b.dither.reset();
    b.dither.lock = cfg_.dither_lock;
    renew(b.limiter);
    b.limiter.max_ma = cfg_.max_ma;
    b.limiter.ma_per_led = cfg_.ma_per_led;
    b.limiter.idle_ma_per_led = cfg_.idle_ma_per_led;
    renew(interp_, frame_s, 1.0f / static_cast<float>(cfg_.draw_fps));
}

// The gained (or, behind a closed gate, zeroed) samples into every analyser's window; the wide hits step as they come.
// With a clock, `acc` (feed's four stage sums) takes each analyser's time and `t` is the last clock reading.
void Core::forward(const float* x, size_t n, int64_t* acc, int64_t& t) {
    analyzer_.feed(x, n);
    if (acc != nullptr) {
        const int64_t now = clock_();
        acc[kStFeedAnalyzer] += now - t;
        t = now;
    }
    pitch_.feed(x, n);
    if (acc != nullptr) {
        const int64_t now = clock_();
        acc[kStFeedPitch] += now - t;
        t = now;
    }
    if (cfg_.wide_hits) {
        WideHit hit;
        const WideScratch scratch{buf_->frame, buf_->fft_out, buf_->fft_out};
        // WideHits.step returns the strongest hit of its samples; over several chunks, the first of the strongest
        if (wide_.step(x, n, scratch, hit) && (!wide_found_ || hit.strength > wide_hit_.strength)) {
            wide_hit_ = hit;
            wide_found_ = true;
        }
        if (acc != nullptr) {
            const int64_t now = clock_();
            acc[kStFeedWide] += now - t;
            t = now;
        }
    }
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

void Core::feed(const float* samples, size_t n) {
    if (buf_ == nullptr) return;
    const int64_t start = clock_ != nullptr ? clock_() : 0;
    int64_t t = clock_ != nullptr ? clock_() : 0;
    int64_t acc[4] = {0, 0, 0, 0};
    int64_t* const timed = clock_ != nullptr ? acc : nullptr;
    float block[kFeedChunk];
    while (n > 0) {
        const size_t take = n < static_cast<size_t>(kFeedChunk) ? n : static_cast<size_t>(kFeedChunk);
        if (cfg_.silence_gate) {
            for (size_t i = 0; i < take; ++i) {
                gate_buf_[gate_head_] = samples[i];
                gate_head_ = (gate_head_ + 1) % kAnalyzerWindow;
            }
        }
        const bool silent = cfg_.silence_gate && !gate_open_;
        for (size_t i = 0; i < take; ++i) block[i] = silent ? 0.0f : samples[i] * cfg_.gain;
        if (timed != nullptr) {
            const int64_t now = clock_();
            acc[kStFeedCopy] += now - t;
            t = now;
        }
        forward(block, take, timed, t);
        samples += take;
        n -= take;
    }
    if (timed != nullptr) {  // one record per call: the call's sum in each stage
        for (int s = 0; s < 4; ++s) {
            if (s == kStFeedWide && !cfg_.wide_hits) continue;
            StageTime& st = profile_.stage[s];
            st.last = acc[s];
            if (acc[s] > st.max) st.max = acc[s];
            st.sum += acc[s];
            ++st.count;
        }
        lap(kStFeedTotal, start);
    }
}

// The silence gate: the raw window's power over the calibrated bins against the room floor's, in dB.
void Core::gate_measure() {
    const float* hann = analyzer_.state().hann;
    float* frame = buf_->fft_out;  // in place
    for (int i = 0; i < kAnalyzerWindow; ++i) frame[i] = gate_buf_[(gate_head_ + i) % kAnalyzerWindow] * hann[i];
    analyzer_.fft().forward(frame, frame, frame);  // the Analyzer's twiddles, the shared scratch
    float sum_w = 0.0f;
    for (int i = 0; i < kAnalyzerWindow; ++i) sum_w += hann[i];
    const float norm = (sum_w / 2.0f) * (sum_w / 2.0f);
    float power = 0.0f;
    for (int k = 0; k < kAnalyzerBins; ++k) {
        if (gate_floor_[k] <= 0.0f) continue;
        const float re = buf_->fft_out[2 * k], im = buf_->fft_out[2 * k + 1];
        power += (re * re + im * im) / norm;
    }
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
    blend_.rebase_time(kRebaseS);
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
    if (cfg_.silence_gate) gate_measure();
    if (timed) lt = lap(kStGate, lt);

    // WledShow._steps / EspShow.analyse: the Analyzer, then Listener.step on its spectrum
    const AnalyzerScratch scratch{buf_->fft_out, buf_->fft_out, buf_->fft_out};  // in place
    analyzer_.step(dt, scratch);
    const float* spectrum = analyzer_.spectrum();
    const float rms_db = analyzer_.rms_db();
    if (timed) lt = lap(kStAnalyzer, lt);

    const float onset = onsets_.step(spectrum, dt_d);
    if (timed) lt = lap(kStOnsets, lt);
    TimbreFrame& tf = timbre_out_;
    timbre_.step(spectrum, dt, tf);
    if (timed) lt = lap(kStTimbre, lt);
    const bool heard = onset > 0.0f;
    tempo_.step(onset, onsets_.now(), heard, heard ? onsets_.last_time() : 0.0f, heard ? onsets_.rise() : kNaN);
    // TempoTracker.step's BarTracker, after the loop clock: reset while the tempo is unknown
    if (tempo_.bpm() <= 0.0f) bars_.reset();
    bars_.step(tempo_.phase(), onset, tempo_.lock());
    // Listener.step: bars, then the blend, then the groove (the Kalman clock's, run inside tempo_.step)
    if (timed) lt = lap(kStTempo, lt);
    int n_beats = 0;
    float beats[kMaxBeats][3] = {};
    if (cfg_.beat_blend) {
        n_beats = blend_.step(tempo_.bpm(), kalman_.state(), tempo_.up(), tempo_.down(), onsets_.now(), beats);
        if (timed) lt = lap(kStBlend, lt);
    }
    ticks_.step(spectrum, dt_d);
    if (timed) lt = lap(kStTicks, lt);
    // colour only: the harmony is told about silence itself rather than the Analyzer's held spectrum
    static const float kNoChroma[12] = {};
    const float* chroma = rms_db >= tempo::LOUD_FLOOR_DB ? tf.chroma_now : kNoChroma;
    const Harmony harmony = harmony_.step(chroma, tf.tonal, dt);
    if (timed) lt = lap(kStHarmony, lt);
    // after the harmony, before the entrance and mood (Listener.step); nothing runs with sway_clock off
    Changes changes;
    if (cfg_.sway_clock) {
        changes = sway_.step(&harmony, dt_d, busy_.step(spectrum, rms_db, dt_d));
        if (timed) lt = lap(kStSway, lt);
    }
    if (entrance_.step(rms_db, dt_d)) mood_.hit = 1.0f;  // whatever the onsets made of it
    float strongest = 0.0f;                             // max((s for _, s in ticks), default=0.0)
    for (int i = 0; i < ticks_.n_ticks(); ++i)
        if (i == 0 || ticks_.tick_strength(i) > strongest) strongest = ticks_.tick_strength(i);
    const float mood = mood_.step(rms_db, onset, tempo_.bpm(), tempo_.confidence(), dt_d, strongest, entrance_.level,
                                  tf.perc_share, ticks_.breadth());
    if (timed) lt = lap(kStEntranceMood, lt);
    const float crash = crash_.step(spectrum, dt);
    if (timed) lt = lap(kStCrash, lt);

    // the bass walk and the melody on the shared 2048-point pitch spectrum; the wide hits stepped as the samples came
    const PitchScratch pscratch{buf_->fft_out, buf_->fft_out, buf_->fft_out};  // in place
    pitch_.step(pscratch);
    if (timed) lt = lap(kStPitch, lt);
    const float walk = walk_.step(pitch_, dt);
    if (timed) lt = lap(kStWalk, lt);
    const Lead lead = melody_.step(pitch_, dt);
    if (timed) lt = lap(kStMelody, lt);
    contrast_.step(spectrum, rms_db, dt);
    if (timed) lt = lap(kStContrast, lt);

    // the show time of this analysis: k0 / draw_fps (k0 = its first draw) = analyses / analysis_hz, the same double
    double t = static_cast<double>(analyses_) / static_cast<double>(cfg_.analysis_hz);
    while (t - static_cast<double>(show_epoch_) * kShowRebaseS >= 2.0 * kShowRebaseS) ++show_epoch_;
    t -= static_cast<double>(show_epoch_) * kShowRebaseS;
    ++analyses_;

    // strip_features(analyzer, heard, t, lift, heard.ticks), then EspShow's (and WledShow._drawn's) options
    Features f;
    for (int i = 0; i < 3; ++i) {
        f.levels[i] = tf.levels[i];
        f.lift[i] = contrast_.lift()[i];
        f.pulse[i] = tf.pulse[i];
    }
    f.beat = analyzer_.beat();
    f.onset = onset;
    f.hit = mood_.hit;
    f.mood = mood;
    f.bpm = tempo_.bpm();
    f.confidence = tempo_.confidence();
    f.phase = tempo_.phase();
    f.loud = mood_.loud;
    f.t = static_cast<float>(t);
    f.n_ticks = ticks_.n_ticks();
    for (int i = 0; i < f.n_ticks; ++i) {
        f.ticks[i][0] = ticks_.tick_x(i);
        f.ticks[i][1] = ticks_.tick_strength(i);
    }
    f.entrance = entrance_.level;
    f.crash = crash;
    f.kick = ticks_.kick();
    f.perc_share = tf.perc_share;
    f.key_hue = tf.key_hue;
    f.tonal = tf.tonal;
    f.centroid = tf.centroid;
    const ColourTurns turns = colour_turns(harmony);
    f.key_turn = turns.key_turn;
    f.key_conf = turns.key_conf;
    f.chord_turn = turns.chord_turn;
    if (harmony.weight > 0.0f) {
        f.theory = harmony.weight;
        f.warmth = harmony.warmth;
        f.tension = harmony.tension;
    }
    f.lock = tempo_.lock();
    f.nudge = tempo_.nudge();
    f.sigma = tempo_.sigma();
    f.bar_pos = bars_.pos;
    f.bar_conf = bars_.conf;
    if (cfg_.beat_blend) {
        f.n_beats = n_beats;
        for (int i = 0; i < n_beats; ++i)
            for (int c = 0; c < 3; ++c) f.beats[i][c] = beats[i][c];
    }
    if (cfg_.sway_clock) {
        f.change_count = changes.count;
        f.change_period = changes.period;
        f.change_age = changes.age;
        f.change_weight = changes.weight;
        f.change_coast = changes.state == 3;
    }
    f.n_groove = kalman_.n_groove();
    for (int i = 0; i < f.n_groove; ++i)
        for (int c = 0; c < 3; ++c) f.groove[i][c] = kalman_.groove()[i][c];
    f.walk = walk;
    f.walk_weight = walk_.weight();
    f.melody = lead.sway;
    f.melody_weight = lead.weight;
    f.melody_note = lead.note;
    f.melody_bend = lead.bend;
    f.melody_pin = true;
    f.melody_glow = cfg_.melody_glow;
    f.rainbow = true;
    f.colour_clock = cfg_.colour_clock;
    if (wide_found_) {  // the hit, then the swarm (WledShow._drawn)
        f.wide = wide_hit_.strength;
        f.n_wide_at = 1 + wide_hit_.n_partials;
        f.wide_at[0][0] = wide_hit_.x_centre;
        f.wide_at[0][1] = wide_hit_.strength;
        for (int i = 0; i < wide_hit_.n_partials; ++i) {
            f.wide_at[1 + i][0] = wide_hit_.partial_x[i];
            f.wide_at[1 + i][1] = wide_hit_.partial_strength[i];
        }
        wide_found_ = false;
    }
    f.swarm = cfg_.swarm;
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
    p.walk_note = walk_.note();
    p.walk_pitch = walk_.pitch();
    p.walk_steps = walk_.steps();
    if (timed) {
        lap(kStFeatures, lt);
        lap(kStAnalyseTotal, start);
    }
}

const char* Core::stage_name(int stage) {
    static const char* const kNames[kStageCount] = {
        "feed analyzer", "feed pitch", "feed wide", "feed copy", "feed total", "gate",     "analyzer", "onsets",
        "timbre",        "tempo",      "ticks",     "harmony",   "entrance+mood", "crash", "pitch fft", "walk",
        "melody",        "contrast",   "features",  "beat blend", "sway clock", "analyse total"};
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
    effects::render(drawn_, cfg_.n_virtual, cfg_.mirror, b.effects, b.rgb);
    output::finish(b.rgb, cfg_.n_virtual, n_leds_, b.gamma_table, cfg_.brightness, cfg_.dither ? &b.dither : nullptr,
                   b.limiter, 1.0f / static_cast<float>(cfg_.draw_fps), b.work, grb);
}

}  // namespace prph
