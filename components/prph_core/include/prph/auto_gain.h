// AutoGain -- device only (no Python counterpart): the mic gain follows how loud the music has been over the last few
// minutes, so the room, the volume knob and where the unit sits stop mattering. The PC's loopback needs none of it.
//
// It tracks the median of the music's level as the calibrated gain alone would give it (`raw` = the show's rms_db minus
// the offset now in the bank, so changing the gain never feeds back), and sets the offset that puts that median at the
// target. The target -22.5 dB is the middle of the swing's window (-27 .. -18): seven real recordings at loopback level
// (lt_sh, 2026-11-16) have a pooled median eased level of -22.7 dB and an interquartile range of -26.8 .. -18.2.
//
// Only music teaches it: the silence gate open (the hop was fed) AND a known tempo (confidence >= TEMPO_CONF_MIN), so talk,
// TV and a quiet room between songs do not pull the gain up. A median tracker (a fixed step towards each new level) rather
// than a mean: quiet tails would drag a mean down. Its step is its speed limit: AG_STEP_DB_PER_S, about 12 dB in 5 minutes,
// so within a song the swing reads the music as it is; for the first AG_WARM_S of music it moves fast (nothing has settled
// yet anyway). The offset is clamped to +-AG_MAX_DB and applied in steps of AG_APPLY_DB. Nothing is saved: init() starts
// at the calibrated gain; restart() (the show off and on) keeps what was learned.
#pragma once

namespace prph {

constexpr float AG_TARGET_DB = -22.5f;      // the music's median level, on the show's rms_db scale (dBFS)
constexpr float AG_MAX_DB = 12.0f;          // the offset stays within this of the calibrated gain
constexpr float AG_STEP_DB_PER_S = 0.04f;   // the median moves at most this fast once warm (2.4 dB a minute)
constexpr float AG_WARM_S = 20.0f;          // seconds of music before it slows down ...
constexpr float AG_WARM_STEP_DB_PER_S = 2.5f;  // ... moving this fast until then
constexpr float AG_APPLY_DB = 0.05f;        // the bank's gain changes in steps of at least this

class AutoGain {
public:
    void reset(float target_db = AG_TARGET_DB);
    // One analysis of dt s: the show's rms_db (after the gain now applied), and whether this hop is music (the gate open
    // and the tempo known). True when the applied offset changed: the caller sets the bank's gain to base x 10^(dB / 20).
    bool step(float rms_db, bool music, float dt);

    float applied_db() const { return applied_db_; }  // the offset in the bank now
    float median_db() const { return median_db_; }    // the tracked raw median (meaningless before the first music)
    float learned_s() const { return learned_s_; }     // seconds of music heard since reset()
    float target_db() const { return target_db_; }

private:
    float target_db_ = AG_TARGET_DB;
    float applied_db_ = 0.0f;
    float median_db_ = 0.0f;
    float learned_s_ = 0.0f;
    bool started_ = false;
};

// 10^(db / 20)
float db_to_gain(float db);

}  // namespace prph
