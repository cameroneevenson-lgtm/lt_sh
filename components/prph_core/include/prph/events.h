// prph::Event and prph::Events -- ports of prph_strk/events.py's Event and EventDetector (docs/M3B_PLAN.md): the one
// detector of every heard flash, on the resonator bank's sub-block readout. The Python (at 258bada) is the spec.
//
// Event: the POD mirror of the NamedTuple, seven floats in the Python's field order, no padding (the dumps and prph_run
// read an Event as kEventFloats floats).
//
// Events (events.py's module docstring has the rules, both sides exactly these):
//  - per sub-block (the bank's 2.22 ms blocks; ResSpectrum.sub, kResSubBands band powers), each populated band's magnitude
//    is the root mean power over the last EVENT_AVG blocks, its level log1p(FLUX_GAIN x magnitude), its rise that level less
//    the one EVENT_LAG blocks back; a band rises past its threshold (EVENT_RATIO x the median of its per-hop rise maxima
//    over EVENT_SPAN_S, or the median + EVENT_JITTER MADs, plus EVENT_FLOOR) and EVENT_MASK of the block's strongest rise;
//  - rising bands at most EVENT_JOIN_GAP apart are one group; a group is taken by the first live event it matches (its
//    attack still spreading, its partial gliding on, a flam's second stroke, the strike's own energy reaching its slower
//    bins) or is born; two unfired attacks whose spans meet are one;
//  - an event fires once past its peak by its span's delay spread (at most EVENT_SPREAD_S), at the centroid of the power
//    rise per Hz it absorbed, its strength against its bands' running peaks, its sharpness from the blocks the rise took, its
//    flatness over the hop's bins in its bands (each against its band's mean); while its bands keep ringing each later hop
//    tops the flash up (ring_s > 0), scaled by the ringing bands' share, level and flatness.
//  - breadth: the share of the bank's bins from BREADTH_LO_HZ up whose log1p level rose more than BREADTH_RISE this hop
//    (the Mood's input, moved from tempo.Ticks verbatim); kick: the strongest strike with at < 1/3.
//
// State lives in EventsState (no allocation after init). Capacities: the live list holds kEventsLiveMax events (the Python
// trims to EVENT_MAX at each hop's end; the room above it is the hop's transient), a group that finds it full evicts the
// oldest fired one, and if there is none is refused and counted in lost(); a hop lists at most kMaxEvents events, the rest
// counted in dropped() as the Python's `dropped`. The vectors run with both at 0.
//
// Precision: float32 throughout the per-sub-block levels (the Python's float64 on float32 inputs); the band table, the
// centroid and the strip positions are double (init and once per fired event).
#pragma once

#include <cstdint>

#include "prph/resonator.h"
#include "prph_constants.h"

namespace prph {

struct Event {
    float at = 0.0f;        // 0..1 along the strip
    float width = 0.0f;     // 0..1 strip units: the event's band span
    float strength = 0.0f;  // 0..1 against its bands' running peaks (a top-up: the ring's level now, scaled)
    float sharp = 0.0f;     // 0..1: 1 for an attack that rose in one sub-block
    float flat = 0.0f;      // 0..1 spectral flatness of the hop's bins inside its bands
    float age_s = 0.0f;     // how long before the hop's time the event peaked (0..hop_s + EVENT_SPREAD_S)
    float ring_s = 0.0f;    // 0 for a strike; a top-up: how long since the strike's peak
};

constexpr int kEventFloats = 7;
static_assert(sizeof(Event) == kEventFloats * sizeof(float), "Event is kEventFloats floats, no padding");
constexpr int kMaxEvents = events::EVENT_MAX;  // events a hop (and echoes), Features' capacity

constexpr int kEventsBands = kResSubBands;                  // populated bands never exceed the 24 geomspace bands
constexpr int kEventsHistMax = 26;                          // frames_spanning(EVENT_SPAN_S, dt) is 25 at 50 Hz, the fastest
constexpr int kEventsLiveMax = kMaxEvents + 4;              // live events (see above)
constexpr int kEventsRows = events::EVENT_LAG + kResMaxSub; // level rows: the lag's history, then the hop's sub-blocks

// tempo.x_of_hz: where a frequency sits along the strip, 0..1 (a third of it for each of TICK_BANDS, log frequency within
// it, clipped at the ends). The events place their strikes with it; the onsets read the band's top edge with it.
double x_of_hz(double hz);

// numpy.median over n float values (n <= kEventsHistMax): sorts `values` in place; the middle element, or for an even n the
// mean of the two middle ones (numpy's semantics). n == 0 gives 0.
float event_median(float* values, int n);

// One live event (events.py _Live): its span in populated-band indices, and what its strike and its ring read.
struct EventLive {
    int lo, hi;
    int64_t born_j, peak_j, last_rise_j;    // absolute sub-block indices since init
    uint32_t span;                          // bit b: the band joined it (events.py: base is not NaN)
    float base[kEventsBands];               // per band of the span: its level EVENT_LAG sub-blocks before it joined
    float top[kEventsBands];                // per band of the span: its highest level since it joined
    float rose[kEventsBands];               // per band: the power rise per Hz absorbed until it fired
    float peak;                             // the largest group energy absorbed before it fired
    float took;                             // its largest group energy this sub-block (0: none)
    float strength, sharp;
    float at, width;                        // set when it fires
    int fired_hop;
    int ref;                                // its span's slowest band's bank delay (sub-blocks) when it fired
    bool quiet, fired, ringing, dead;
};

struct EventsState {
    int n_bands;                            // populated sub-block bands (23 at 22.05 kHz)
    int band[kEventsBands];                 // each one's band number (the column of ResSpectrum.sub)
    int start[kEventsBands], end[kEventsBands];   // each one's bins [start, end) in the bank (air bins too)
    int delay_subs[kEventsBands];           // its bins' mean bank delay in sub-blocks
    float per_hz[kEventsBands];             // exp(-log_f): a bin's power over its width
    double log_f[kEventsBands];             // mean of log(bin Hz) over the band's bins
    double delay_s[kEventsBands];           // its bins' mean bank delay, s
    float x[kEventsBands], x_lo[kEventsBands], x_hi[kEventsBands];   // the band's centre and edges along the strip
    double sub_s;                           // a sub-block, s
    int glide_subs, gap_subs, ring_max_subs, spread_subs;
    int breadth_lo;                         // the first of the kResBins bins the breadth counts (BREADTH_LO_HZ and up)

    // history carried across hops
    float p_hist[events::EVENT_AVG - 1 > 0 ? events::EVENT_AVG - 1 : 1][kEventsBands];  // the last band powers
    float lvl[kEventsRows][kEventsBands];   // levels: rows 0..EVENT_LAG-1 the lag history, then this hop's
    float msq[kEventsRows][kEventsBands];   // the matching mean powers (the lagged magnitude squared, for the rise per Hz)
    int64_t j;                              // the next sub-block's index since init
    int64_t seen;                           // sub-blocks since init or drop_history (rises need EVENT_LAG + EVENT_AVG - 1)
    int hop;
    float hist[kEventsHistMax][kEventsBands];   // per hop: each band's largest rise (oldest first from hist_head)
    int hist_head, hist_count;
    float hop_max[kEventsBands];
    bool has_hop_max;
    float peak[kEventsBands];               // each band's running peak strike energy
    float prev_level[kResBins];             // the breadth's: log1p(FLUX_GAIN x mag) of the previous hop
    bool has_prev;

    EventLive live[kEventsLiveMax];
    int n_live;

    float breadth, kick;
    int64_t events_total;                   // strikes counted since init
    int64_t dropped;                        // events past kMaxEvents in one hop, since init
    int64_t lost;                           // groups refused by a full live list, since init
    int n_events;
    Event out[kMaxEvents];
    float span_lo[kMaxEvents];              // per event in out: a strike's span's bottom edge on the strip (EventDetector.spans)
};

class Events {
public:
    // The band table from the bank's design at `rate` (resonator.design: the sub-block bands, their bins' delays); state
    // zero. False for a rate the bank refuses.
    bool init(int rate);

    // EventDetector.step: this hop's strikes (in sub-block order), then its top-ups. `dt` is 1 / analysis_hz.
    void step(const ResSpectrum& spec, float dt);

    int n_events() const { return s_.n_events; }
    const Event& event(int i) const { return s_.out[i]; }
    float breadth() const { return s_.breadth; }
    float kick() const { return s_.kick; }
    // Event i's span's bottom edge on the strip (a strike's; EventDetector.spans; 0 for a top-up).
    float span_lo(int i) const { return s_.span_lo[i]; }
    int64_t events_total() const { return s_.events_total; }
    int64_t dropped() const { return s_.dropped; }
    int64_t lost() const { return s_.lost; }
    // Forget the level history (the device's silence gate opening): the next rises are read from fresh levels.
    void drop_history() { s_.seen = 0; }
    const EventsState& state() const { return s_; }

private:
    void sub_block(int64_t j, int64_t j0, int n, const float* rise, const float* prise, const float* before,
                   const float* thr, const float* mag, int mag_n);
    bool matches(const EventLive& e, int lo, int hi, const int* idx, int n_idx, int64_t j) const;
    void merge_attacks();
    bool fire(int at, const float* mag, int mag_n, const float* thr, float age_s, int64_t j_now);
    float flatness_of(const float* mag, int mag_n, const int* bands, int n_bands) const;
    void ring(const float* mag, int mag_n, const float* level, int64_t j_now);
    void remove_live(int i);
    void push_event(const Event& e, float span_lo = 0.0f);

    EventsState s_;
};

}  // namespace prph
