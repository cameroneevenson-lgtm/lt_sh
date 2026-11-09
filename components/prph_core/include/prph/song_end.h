// prph::SongEnd -- port of prph_strk/song_end.py `SongEnd` (docs/GLOW_TAIL_LANDING_PLAN.md 2.4, item 5): the soft landing
// after a song ends, 0..1 (eased inside). Not the beat-landing meter (tempo.LandingMeter): the song's end, SOFT_*.
// Reproduced to the letter of the Python; no constant is typed here (prph_constants.h, namespace prph::song_end). Its clocks
// take the Python's dt as a double, as Entrance and Rise do (mood.h): the timers are float64 sums, the two level eases float32.
#pragma once

namespace prph {

struct SongEnd {
    float landing = 0.0f;

    // One hop of the loudness (ResSpectrum.rms_db); the new landing (also `landing`).
    float step(float rms_db, double dt);

    // Internal state, exposed for the parity test (the Python's underscored fields).
    int phase() const { return phase_; }
    double played() const { return played_; }
    double quiet() const { return quiet_; }

private:
    void rearm();
    double shape() const;

    int phase_ = 0;           // 0 waiting for an end, 1 landing (in, hold, out), 2 woken by a sound
    double played_ = 0.0;     // seconds of music, saturating at SOFT_PLAYED_S
    bool has_fast_ = false;
    float fast_ = 0.0f, slow_ = 0.0f;
    double age_ = 0.0;
    double quiet_ = 0.0;      // seconds of silence since the music stopped
    bool fade_ = false;       // the level was falling away when the silence began
    double t_ = 0.0;          // seconds since the landing (or the wake) began
    double from_ = 0.0;       // the landing when a sound woke it
};

}  // namespace prph
