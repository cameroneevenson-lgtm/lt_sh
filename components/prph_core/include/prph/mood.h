// prph::Mood, prph::Entrance and prph::Rise -- ports of prph_strk/tempo.py `Mood`, `Entrance` (ESP32 port task 9) and
// `Rise` (docs/DYNAMIC_CONTRAST_PLAN.md 2).
// Both take their inputs from the Listener's upstream values (dB level, onset strength, tempo terms); they own no
// spectrum. State lives in the structs; the Python "deques" are fixed-capacity rings that drop their oldest entry on
// overflow (never grow, never allocate). The Python is reproduced to the letter; no constant is typed here.
//
// Time: the clocks are the Python's, float64 sums of dt (pass the Python's dt, 1 / analysis_hz as a double: Core does), and
// every timestamp and timer they compare is a double, compared as the Python compares it: a window edge on a frame edge
// (HIT_SPAN_S is 25 frames at 25 Hz, ENTRANCE_RISE_S 10 at 50 Hz) goes the Python's way. A double clock needs no rebase.
#pragma once

namespace prph {

constexpr float kRebaseS = 256.0f;  // Core's analysis-clock rebase (core.h): a power of two, so the subtraction is exact

struct Mood {
    // Ring capacities: DENSITY_SPAN_S (4 s) and HIT_SPAN_S (1 s) of frames at the 50 Hz ceiling, with slack for the
    // float clock's rounding. Overflow drops the oldest entry.
    static constexpr int kOnsetCap = 256;
    static constexpr int kLoudCap = 64;

    float mood = 0.0f;
    float loud = 0.0f;
    float hit = 0.0f;  // the Listener sets this to 1.0 itself on the frame the Entrance fires
    float density = 0.0f;

    Mood();

    // One frame. `hit_strength` NaN means "the onset's" (Python None). Returns the new mood.
    // `rise` is Rise.rise this frame: its upward crossing of RISE_HIT opens a window for the drop accent.
    float step(float rms_db, float onset_strength, float bpm, float confidence, double dt, float hit_strength,
               float entrance, float perc_share, float onset_breadth, float rise);

    // Internal state, exposed for the parity test (the Python's underscored fields).
    float peak_db() const { return peak_db_; }
    double now() const { return now_; }
    float breadth() const { return breadth_; }
    double surge_until() const { return surge_until_; }
    float rise_last() const { return rise_last_; }
    double rise_until() const { return rise_until_; }
    int onset_count() const { return onset_n_; }
    float onset_weight_sum() const;
    int loud_hist_count() const { return loud_n_; }

private:
    struct Stamp {
        double t;
        float v;
    };
    float peak_db_;
    double now_ = 0.0;
    float breadth_ = 1.0f;
    double surge_until_ = -1.0;
    float rise_last_ = 0.0f;      // the rise on the frame before, for its upward crossing of RISE_HIT
    double rise_until_ = -1.0;    // the window a rise's crossing opens for the drop accent; closed by the first one fired
    Stamp onsets_[kOnsetCap] = {};
    int onset_head_ = 0, onset_n_ = 0;
    Stamp loud_hist_[kLoudCap] = {};
    int loud_head_ = 0, loud_n_ = 0;
};

struct Entrance {
    static constexpr int kRecentCap = 32;  // ENTRANCE_RISE_S (0.2 s) of frames at 50 Hz, with slack

    float level = 0.0f;

    // Advance one frame; true on the frame the entrance fires.
    bool step(float rms_db, double dt);

    bool has_avg() const { return has_avg_; }
    float avg() const;  // NaN until the first frame (Python None)
    float power() const { return power_; }
    double above_for() const { return above_for_; }
    double quiet_for() const { return quiet_for_; }
    double held() const { return held_; }
    double now() const { return now_; }
    int recent_count() const { return recent_n_; }

private:
    struct Stamp {
        double t;
        float v;
    };
    bool has_avg_ = false;
    float avg_ = 0.0f;
    float power_ = 0.0f;
    double above_for_ = 0.0;
    double quiet_for_ = 0.0;
    double held_ = 0.0;
    double now_ = 0.0;
    Stamp recent_[kRecentCap] = {};
    int recent_head_ = 0, recent_n_ = 0;
};

// How far the music now stands over the song's own last ~15 s, 0..1: two averages of the same level in dB, quick and slow
// (plain running means until they have heard RISE_FAST_S / RISE_SLOW_S of music); their difference is what a gain change on
// the whole recording cancels. The age is a double clock, as the Python's float64; the averages are float32.
struct Rise {
    float rise = 0.0f;

    // Advance one frame; the new rise (also `rise`).
    float step(float rms_db, double dt);

    float fast() const;  // NaN until the first heard frame (Python None)
    float slow() const { return slow_; }
    double age() const { return age_; }

private:
    bool has_fast_ = false;
    float fast_ = 0.0f;
    float slow_ = 0.0f;
    double age_ = 0.0;
};

// Where the music sits right now, -1 (quiet) .. 1 (loud) (tempo.Swing, docs/SONG_CONTRAST_PLAN.md 2): the level in dB eased
// over SWING_NOW_S (one pole, seeded on the first heard frame), mapped linearly between the fixed points SWING_QUIET_DB and
// SWING_LOUD_DB, clamped. Silence holds the level and eases the swing to 0; music back after silence walks the swing to its
// value on the same pole (`rejoin`) instead of jumping. No memory of the song. Float32 throughout, as the Rise.
struct Swing {
    float swing = 0.0f;

    // Advance one frame; the new swing (also `swing`).
    float step(float rms_db, double dt);

    float now() const;  // NaN until the first heard frame (Python None)
    bool rejoin() const { return rejoin_; }

private:
    bool has_now_ = false;
    float now_ = 0.0f;
    bool rejoin_ = false;
};

}  // namespace prph
