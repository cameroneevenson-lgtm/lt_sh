// prph::Mood and prph::Entrance -- ports of prph_strk/tempo.py `Mood` and `Entrance` (ESP32 port task 9).
// Both take their inputs from the Listener's upstream values (dB level, onset strength, tempo terms); they own no
// spectrum. State lives in the structs; the Python "deques" are fixed-capacity rings that drop their oldest entry on
// overflow (never grow, never allocate). The Python is reproduced to the letter; no constant is typed here.
//
// Time: the clocks are the Python's, float64 sums of dt (pass the Python's dt, 1 / analysis_hz as a double: Core does), and
// every timestamp and timer they compare is a double, compared as the Python compares it: a window edge on a frame edge
// (HIT_SPAN_S is 25 frames at 25 Hz, ENTRANCE_RISE_S 10 at 50 Hz) goes the Python's way. A double clock needs no rebase.
#pragma once

namespace prph {

constexpr float kRebaseS = 1024.0f;  // Core's analysis-clock rebase (core.h): a power of two, so the subtraction is exact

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
    float step(float rms_db, float onset_strength, float bpm, float confidence, double dt, float hit_strength,
               float entrance, float perc_share, float onset_breadth);

    // Internal state, exposed for the parity test (the Python's underscored fields).
    float peak_db() const { return peak_db_; }
    double now() const { return now_; }
    float breadth() const { return breadth_; }
    double surge_until() const { return surge_until_; }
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

}  // namespace prph
