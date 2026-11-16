// prph::Core -- the show on the device: the analysis in tools/esp_profile.py EspShow's order (WledShow._steps' mono path)
// and the draw (EspShow.draw), parity-checked against the Python frame for frame (tools/build_core.py's G2).
//
// The firmware's calls:
//   once:       Core core (static or heap: sizeof(Core) bytes);  Buffers* buf (heap_caps_malloc, sizeof(Buffers) bytes)
//               core.init(cfg, *buf)               -> false on a Config it cannot run (nothing else allocates, ever)
//   each time the show starts (IDLE_SHOW entered):  core.restart()   -- a fresh show, as the Python's `_ears()`: every
//               analyser, the clocks, the effect state, the dither, the limiter and the interpolator; show time 0
//   analysis task, per hop of hop() samples (cfg.sample_rate / cfg.analysis_hz: 441 at 50 Hz, 882 at 25 Hz):
//               core.feed(mic samples as -1..1 floats, n)   -- any chunking; raw into the resonator bank (its readout
//                                                              carries the gain and the mic curve)
//               core.analyse(f)                             -- one analysis step on what was fed
//               { lock } core.push(f) { unlock }            -- hand it to the draw side
//   draw task, per frame:
//               { lock } core.render(t, grb) { unlock }     -- t = seconds since restart() (draw k at k / draw_fps), grb =
//               n_leds() x 3 bytes in G R B wire order (output 0's pixels first, then output 1's); two buffers let one
//               transmit while the next is drawn
//
// The resonator bank (docs/RESONATOR_PLAN.md) is the one analysis: Core runs prph::Resonators, fed in feed() (kStFeedBank)
// and read once per analysis (kStBankRead) into spectrum(), and every analyser (the Analyzer's levels and beat, the event
// detector, the onsets (its strikes: the events step before them), the Timbre, the melody, the contrast, and the loudness
// the gates, Entrance, Rise and Mood read: spec_.rms_db) steps on that readout (M6: the FFTs are gone). Behind a closed
// silence gate the readout is zeroed (mag 0, ifreq NaN, rms_db -180) while the bank keeps running on the room, from the
// hop after the gate's decision.
//
// Threading: feed and analyse touch only the analysis state (Core's members); push and render
// touch only the draw state (the interpolator, Buffers' effect state, dither, limiter, rgb). One lock around push and
// render is all two tasks need. restart() and init() must run with both tasks parked.
//
// Time: the analysers get the Python's dt (1 / analysis_hz; the clocks whose window edges fall on frame edges take it as
// a double and sum it as the Python's float64 does, so those edges go the Python's way). The analysis times are
// k0 / draw_fps as in the profile, kept as whole analyses since restart(). Two rebases keep the float clocks small over an
// all-night show, both invisible to what is drawn:
//  - the analysis clock (OnsetDetector's now, handed on as a float, and the times the TempoTracker and the Kalman clock
//    store from it) moves back by kRebaseS (256 s, a power of two: exact) once it passes 2 x kRebaseS, all three
//    together, so they live in [256, 512) s with the show time's 3e-5 s of grain (a clock 256 s or more in keeps every
//    frame-to-frame dt exact: Sterbenz). Mood and Entrance keep their own double clocks, which need none, and
//    nothing compares them with it.
//  - the show time (Features.t, the interpolator, the effect state's frame time, freeze and queued sparks) moves back by
//    kShowRebaseS (240 s: a whole number of analyses and draws at every rate the port runs) once it passes twice that, so a
//    float show time keeps 3e-5 s resolution. The drawing reads only differences of show times, so any such shift is
//    invisible; 240 s is kept from when the 2-minute colour clock (gone 2026-11-03) also had to turn whole.
//
// Silence gate (cfg.silence_gate, device only, OUTSIDE parity: the Python has no counterpart and every parity run has it
// off): every analysis the bank's raw (pre-gain, pre-curve) power summed over its bins in MIC_BAND_LO_HZ..MIC_BAND_HI_HZ
// (4 x Resonators::raw_power: a sine of amplitude A reads A^2, as in the calibration's spectrum) is compared with the room
// floor measured at calibration (MIC_FLOOR_DB, prph_mic_curve.h: per bin of a 4096-point Hann spectrum, whose noise
// bandwidth is 1.5 rate / 4096 Hz), scaled at init to each bin's own noise bandwidth (Resonators::enbw_hz). The gate opens
// when the sound stands kGateOpenDb over the floor and closes after kGateHoldS under kGateCloseDb; while it is closed the
// analysers read a silent readout, so the show sees the digital silence the PC's loopback gives (SILENCE_RMS fires, the
// levels fade, the mood falls). The decision applies from the next hop on (one hop of latency). It starts closed. Costs a
// sum over the bins per analysis. Checked on the unit through /status (Core::gate_open, Core::gate_db).
// An opening is not a fresh show: the PC's show keeps its analysers through a silent loopback while it is lit (fresh ears
// only when it is turned on), and so does this. The entrance (and the drop swell it brings) then fires after a
// pause as the Python's does on the same zeros, one hop later: after about 5 s of pause in steady music, never after a
// 1-3 s one (prph_tests "core silence gate and the entrance"). A fresh show could not fire one for ENTRANCE_QUIET_S.
#pragma once

#include <cstddef>
#include <cstdint>

#include "prph/analyzer.h"
#include "prph/auto_gain.h"
#include "prph/buffers.h"
#include "prph/config.h"
#include "prph/contrast.h"
#include "prph/events.h"
#include "prph/features.h"
#include "prph/harmony.h"
#include "prph/interpolator.h"
#include "prph/kalman.h"
#include "prph/mood.h"
#include "prph/onset.h"
#include "prph/pitch.h"
#include "prph/resonator.h"
#include "prph/sections.h"
#include "prph/song_end.h"
#include "prph/tail.h"
#include "prph/tempo.h"
#include "prph/timbre.h"

namespace prph {

constexpr double kShowRebaseS = 240.0;                  // whole analyses and draws at 25-50 Hz and 25-200 fps
constexpr int kTimbreHistFrames = 17;                   // timbre_hpss_frames at 50 Hz, the fastest analysis
constexpr float kGateOpenDb = 6.0f;                     // silence gate: open this far over the room floor ...
constexpr float kGateCloseDb = 3.0f;                    // ... close under this ...
constexpr float kGateHoldS = 1.0f;                      // ... once it has stayed under it this long

// Per-stage timing (Core::set_clock): what feed() and analyse() spent in each stage, in the clock's microseconds. A feed()
// call sums its chunks, so a stage is the whole call's time in it. The stages of each span are timed back to back; the span
// total is read on its own, so total minus the sum of the stages is what fell outside them (the clock calls themselves, and
// anything that preempted the task there).
enum Stage : int {
    kStFeedBank,        // feed: Resonators.feed (the bank, on the raw samples)
    kStFeedTotal,       // feed: the whole call
    kStBankRead,        // analyse: the analysis-clock rebase check and Resonators.read
    kStGate,            // analyse: the silence gate (its sum over the bank's raw powers) and the readout's zeroing behind it
    kStAnalyzer,        // analyse: Analyzer.step
    kStOnsets,
    kStTimbre,
    kStTempo,           // TempoTracker.step
    kStHarmony,
    kStEntranceMood,    // Entrance.step, TailMeter.step, SongEnd.step, Rise.step, the strongest strike and Mood.step
    kStEvents,          // Events.step (the one event detector, on the bank's sub-block readout; steps before the onsets, M4)
    kStBar,             // TempoTracker.bar_step (the bar meter on the hop's strikes, after the events)
    kStMelody,
    kStContrast,
    kStSections,        // SectionMemory.step (the section memory on this hop's harmony and bar, docs/GLOW_TAIL_LANDING_PLAN.md 1.5)
    kStFeatures,        // the show time, the Features and the probe
    kStAnalyseTotal,    // analyse: the whole call
    kStageCount
};
constexpr int kFeedStages = kStFeedTotal;   // the feed stages (kStFeedBank)

struct StageTime {
    int64_t last = 0, max = 0, sum = 0, count = 0;     // the clock's microseconds
    double mean() const { return count > 0 ? static_cast<double>(sum) / static_cast<double>(count) : 0.0; }
};

struct Profile {
    StageTime stage[kStageCount];
};

// What an analysis read beyond Features: the parity harness's extra fields (tools/esp_profile.py EXTRAS).
struct Probe {
    float flux = 0.0f;              // OnsetDetector.flux
    float rise = 0.0f;              // OnsetDetector.rise (NaN until measured)
    float rms_db = 0.0f;            // Analyzer.rms_db
    float density = 0.0f;           // Mood.density
    float chroma_now[12] = {};      // the timbre's chroma of this frame
    Harmony harmony;                // chord and key (their names are the profile's `chord` and `key`)
    int n_events = 0;               // the Kalman clock's events this frame
    ClockEvent events[kMaxClockEvents] = {};
    float melody_pitch = 0.0f;      // MIDI or NaN
    int melody_notes = 0;
};

class Core {
public:
    // Builds the tables (the curve, gamma, the gate's floor) and constructs `buf` in place, then restart(). False (and
    // nothing to run) on a Config outside what the port carries: analysis_hz 1..50 dividing sample_rate and draw_fps,
    // n_virtual 1..288, the two outputs 1..360 LEDs together, a rate the bank refuses.
    bool init(const Config& cfg, Buffers& buf);
    // A fresh show (the Python's `_ears()`): show time 0, every analyser, clock and draw state as new. Keeps the tables.
    void restart();

    // The mic gain anew (Config::gain, the bank's readout), e.g. from a button; everything else is kept, the show runs on.
    // With auto_gain it is the base the learned offset rides on. Call it between hops on the task that feeds and analyses.
    // The silence gate reads the raw powers: it does not move.
    void set_gain(float gain);
    // auto_gain's state (applied offset, tracked median, seconds learned); kept by restart(), cleared by init().
    const AutoGain& auto_gain() const { return auto_gain_; }

    // Samples (-1..1) in any chunking, raw into the bank (the gain is its readout's).
    void feed(const float* samples, size_t n);
    // One analysis step (1 / analysis_hz s) on what was fed; `out` gets its Features (Features.t its show time).
    void analyse(Features& out);
    // Hands an analysis to the draw side (the interpolator). Every analysis, in order.
    void push(const Features& f);
    // The frame for show time t (seconds since restart(), at or after the latest push): n_leds() x 3 bytes, G R B.
    void render(double t, uint8_t* grb);

    // Timing, off by default: with no clock nothing is read or recorded, and what the show makes is the same bit for bit
    // with one. `now_us` is a monotonic microsecond counter (esp_timer_get_time; the host's steady_clock). Set it with both
    // tasks parked, like restart(); it survives restart() and init(). The profile is the latest feed()/analyse() calls'
    // numbers since the last reset_profile() (restart() leaves it alone).
    void set_clock(int64_t (*now_us)()) { clock_ = now_us; }
    const Profile& profile() const { return profile_; }
    void reset_profile() { profile_ = Profile{}; }
    static const char* stage_name(int stage);

    // Recurring numbers.
    int hop() const { return hop_; }
    int n_leds() const { return n_leds_; }
    int draws_per_analysis() const { return cfg_.draw_fps / cfg_.analysis_hz; }
    double draw_time(int64_t k) const { return static_cast<double>(k) / static_cast<double>(cfg_.draw_fps); }
    int64_t analyses() const { return analyses_; }          // since restart()
    const Config& config() const { return cfg_; }
    const Probe& probe() const { return probe_; }           // the latest analysis's extras
    // the bank's latest readout (zeroed behind a closed gate); its sub-blocks stay in the bank, valid until the next feed()
    const ResSpectrum& spectrum() const { return spec_; }
    const Resonators& bank() const { return bank_; }
    bool gate_open() const { return gate_open_; }
    float gate_db() const { return gate_db_; }              // the latest hop's power over the room floor, dB
    float analysis_clock() const { return onsets_.now(); }  // the onset clock the tracker reads (rebased, see above)

    // The two rebases (normally automatic, see above); public so a test can force one.
    void rebase_analysis_clock();
    void rebase_show_clock();

private:
    void gate_measure();
    int64_t lap(Stage s, int64_t since);

    Config cfg_;
    Buffers* buf_ = nullptr;
    int hop_ = 0;
    int n_leds_ = 0;
    float dt_ = 0.04f;

    // the analysers (EspShow's), in the order analyse() steps them
    Analyzer analyzer_;
    OnsetDetector onsets_;
    TimbreMeter timbre_;
    TimbreFrame timbre_out_{};
    float timbre_history_[kTimbreHistFrames * kTimbreBins];
    KalmanClock kalman_;
    TempoTracker tempo_;
    HarmonyTracker harmony_;
    Entrance entrance_;
    TailMeter tail_;            // the five show features' meters (docs/GLOW_TAIL_LANDING_PLAN.md 1.2)
    SongEnd song_end_;
    Rise rise_;
    Swing swing_;
    AutoGain auto_gain_;  // not renewed by restart(): what it learned stays until init()
    Mood mood_;
    SectionMemory sections_;
    Melody melody_;
    Events events_;
    Contrast contrast_;
    Resonators bank_;           // the resonator bank: the one analysis, read every analysis
    ResSpectrum spec_{};

    // the silence gate
    float gate_floor_[kResBins];        // the room floor's raw power at each bank bin, 4x (0: outside the calibrated bands)
    float gate_floor_sum_ = 0.0f;
    bool gate_open_ = false;
    bool prev_fed_open_ = true;   // the previous hop was fed with the gate open (events_.drop_history on the edge)
    float gate_quiet_s_ = 0.0f;
    float gate_db_ = 0.0f;

    // time
    int64_t analyses_ = 0;           // analyses since restart()
    int64_t show_epoch_ = 0;         // show-time rebases so far (the analysis side's count) ...
    int64_t draw_epoch_ = 0;         // ... and the draw side's
    Probe probe_;

    int64_t (*clock_)() = nullptr;
    Profile profile_;

    // the draw side
    Interpolator interp_;
    Features drawn_;
};

}  // namespace prph
