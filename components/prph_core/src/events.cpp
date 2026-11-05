// See events.h. Python reference: prph_strk/events.py EventDetector (docs/M3B_PLAN.md section 2), at 258bada.
#include "prph/events.h"

#include <cmath>
#include <cstring>
#include <limits>

#include "prph/interpolator.h"  // frames_spanning

namespace prph {

namespace {
namespace ev = events;
namespace tp = tempo;

constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr int kAvgRows = ev::EVENT_AVG - 1;

float fmaxf_(float a, float b) { return a > b ? a : b; }
float fminf_(float a, float b) { return a < b ? a : b; }
float clip01(float v) { return fminf_(1.0f, fmaxf_(0.0f, v)); }

// tempo.x_of_hz: low to high, a third of the strip for each of TICK_BANDS and log frequency within it.
double x_of_hz(double hz) {
    for (int third = 0; third < 3; ++third) {
        const double lo = tp::TICK_BANDS[third][0], hi = tp::TICK_BANDS[third][1];
        if (hz < hi || third == 2) {
            const double v = (third + std::log((hz > lo ? hz : lo) / lo) / std::log(hi / lo)) / 3.0;
            return v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v);
        }
    }
    return 1.0;
}

void sort_small(float* a, int n) {
    for (int i = 1; i < n; ++i) {
        const float v = a[i];
        int j = i - 1;
        while (j >= 0 && a[j] > v) {
            a[j + 1] = a[j];
            --j;
        }
        a[j + 1] = v;
    }
}

inline int hist_slot(const EventsState& s, int i) { return (s.hist_head + i) % kEventsHistMax; }
}  // namespace

float event_median(float* values, int n) {
    if (n <= 0) return 0.0f;
    sort_small(values, n);
    if (n % 2 == 1) return values[n / 2];
    return (values[n / 2 - 1] + values[n / 2]) * 0.5f;
}

bool Events::init(int rate) {
    EventsState& s = s_;
    ResLayout lay;
    if (!res_layout(rate, lay)) return false;
    std::memset(static_cast<void*>(&s), 0, sizeof(s));
    s.sub_s = static_cast<double>(lay.sub_len) / static_cast<double>(rate);

    int count[kEventsBands] = {};
    int first[kEventsBands], last[kEventsBands];
    double sum_log[kEventsBands] = {}, sum_delay[kEventsBands] = {};
    s.breadth_lo = kResBins;
    for (int k = 0; k < lay.n_bins; ++k) {
        ResBinInfo info;
        res_bin_info(rate, k, info);
        if (k < kResBins && s.breadth_lo == kResBins && info.hz >= static_cast<double>(tp::BREADTH_LO_HZ)) s.breadth_lo = k;
        const int b = info.sub_band;
        if (b < 0) continue;
        if (count[b] == 0) first[b] = k;
        last[b] = k;
        ++count[b];
        sum_log[b] += std::log(info.hz);
        sum_delay[b] += info.delay_s;
    }
    // np.geomspace(RES_SUB_LO_HZ, RES_SUB_HI_HZ, RES_SUB_BANDS + 1)
    double edges[kResSubBands + 1];
    const double e_lo = resonator::RES_SUB_LO_HZ, e_hi = resonator::RES_SUB_HI_HZ;
    for (int j = 0; j <= kResSubBands; ++j) edges[j] = e_lo * std::pow(e_hi / e_lo, static_cast<double>(j) / kResSubBands);
    edges[0] = e_lo;
    edges[kResSubBands] = e_hi;

    int n = 0;
    for (int b = 0; b < kResSubBands; ++b) {
        if (count[b] == 0) continue;
        s.band[n] = b;
        s.start[n] = first[b];
        s.end[n] = last[b] + 1;
        s.log_f[n] = sum_log[b] / count[b];
        s.delay_s[n] = sum_delay[b] / count[b];
        s.per_hz[n] = static_cast<float>(std::exp(-s.log_f[n]));
        s.x[n] = static_cast<float>(x_of_hz(std::exp(s.log_f[n])));
        s.x_lo[n] = static_cast<float>(x_of_hz(edges[b]));
        s.x_hi[n] = static_cast<float>(x_of_hz(edges[b + 1]));
        s.delay_subs[n] = static_cast<int>(std::nearbyint(s.delay_s[n] / s.sub_s));
        ++n;
    }
    s.n_bands = n;
    auto subs = [&](double seconds) { return static_cast<int>(std::nearbyint(seconds / s.sub_s)); };
    s.spread_subs = subs(ev::EVENT_SPREAD_S) > 1 ? subs(ev::EVENT_SPREAD_S) : 1;
    s.glide_subs = subs(ev::EVENT_GLIDE_S);
    s.gap_subs = subs(ev::EVENT_GAP_S);
    s.ring_max_subs = subs(ev::EVENT_RING_MAX_S);
    return true;
}

void Events::remove_live(int i) {
    EventsState& s = s_;
    for (int k = i; k + 1 < s.n_live; ++k) s.live[k] = s.live[k + 1];
    --s.n_live;
}

void Events::push_event(const Event& e) {
    EventsState& s = s_;
    if (s.n_events < kMaxEvents) {
        s.out[s.n_events++] = e;
    } else {
        ++s.dropped;
    }
}

void Events::step(const ResSpectrum& spec, float dt) {
    EventsState& s = s_;
    const int nb = s.n_bands;
    s.n_events = 0;

    // the bank's bins, then the air bins where the rate has them (events.py: mag = concatenate([mag, air]))
    float mag[kResMaxBins];
    std::memcpy(mag, spec.mag, sizeof(float) * kResBins);
    int mag_n = kResBins;
    if (spec.n_air > 0) {
        std::memcpy(mag + kResBins, spec.air, sizeof(float) * static_cast<size_t>(spec.n_air));
        mag_n += spec.n_air;
    }

    // breadth (moved from Ticks verbatim)
    {
        int rising = 0;
        for (int i = 0; i < kResBins; ++i) {
            const float level = std::log1p(tp::FLUX_GAIN * mag[i]);
            const float rise = s.has_prev ? fmaxf_(0.0f, level - s.prev_level[i]) : 0.0f;
            s.prev_level[i] = level;
            if (i >= s.breadth_lo && rise > tp::BREADTH_RISE) ++rising;
        }
        s.has_prev = true;
        s.breadth = static_cast<float>(rising) / static_cast<float>(kResBins - s.breadth_lo);
    }

    const int n = spec.n_sub < kResMaxSub ? spec.n_sub : kResMaxSub;

    // each band's threshold from the previous hops' largest rises (2.1)
    if (s.has_hop_max) {
        if (s.hist_count == kEventsHistMax) {
            s.hist_head = (s.hist_head + 1) % kEventsHistMax;
            --s.hist_count;
        }
        std::memcpy(s.hist[hist_slot(s, s.hist_count)], s.hop_max, sizeof(float) * kEventsBands);
        ++s.hist_count;
        int keep = frames_spanning(ev::EVENT_SPAN_S, dt);
        if (keep > kEventsHistMax) keep = kEventsHistMax;
        while (s.hist_count > keep) {
            s.hist_head = (s.hist_head + 1) % kEventsHistMax;
            --s.hist_count;
        }
    }
    float thr[kEventsBands];
    if (s.hist_count > 0) {
        float column[kEventsHistMax];
        for (int b = 0; b < nb; ++b) {
            for (int i = 0; i < s.hist_count; ++i) column[i] = s.hist[hist_slot(s, i)][b];
            const float med = event_median(column, s.hist_count);
            for (int i = 0; i < s.hist_count; ++i) column[i] = std::fabs(s.hist[hist_slot(s, i)][b] - med);
            const float mad = event_median(column, s.hist_count);
            thr[b] = fmaxf_(ev::EVENT_RATIO * med, med + ev::EVENT_JITTER * mad) + ev::EVENT_FLOOR;
        }
    } else {
        for (int b = 0; b < nb; ++b) thr[b] = ev::EVENT_FLOOR;
    }
    const float decay = std::exp(-dt / ev::EVENT_PEAK_TAU_S);
    for (int b = 0; b < nb; ++b) s.peak[b] *= decay;
    for (int b = 0; b < nb; ++b) s.hop_max[b] = 0.0f;
    s.has_hop_max = true;

    float last_level[kEventsBands];
    for (int b = 0; b < nb; ++b) last_level[b] = s.lvl[ev::EVENT_LAG - 1][b];
    s.kick = 0.0f;

    if (n > 0) {
        const int64_t j0 = s.j;
        float hop_top[kEventsBands];
        for (int b = 0; b < nb; ++b) hop_top[b] = -kInf;
        for (int i = 0; i < n; ++i) {
            float rise[kEventsBands], prise[kEventsBands];
            const bool early = s.seen + i < ev::EVENT_LAG + ev::EVENT_AVG - 1;   // before 6 sub-blocks, nothing rises
            float* lrow = s.lvl[ev::EVENT_LAG + i];
            float* mrow = s.msq[ev::EVENT_LAG + i];
            for (int b = 0; b < nb; ++b) {
                const int col = s.band[b];
                float acc = 0.0f;   // the last EVENT_AVG band powers, the older ones from the hop before
                for (int a = 0; a < ev::EVENT_AVG; ++a) {
                    const int k = i - (ev::EVENT_AVG - 1) + a;
                    acc += k >= 0 ? spec.sub[k][col] : s.p_hist[kAvgRows + k][b];
                }
                const float m2 = acc / static_cast<float>(ev::EVENT_AVG);
                const float level = std::log1p(tp::FLUX_GAIN * std::sqrt(m2));
                lrow[b] = level;
                mrow[b] = m2;
                if (early) {
                    rise[b] = 0.0f;
                    prise[b] = 0.0f;
                } else {
                    rise[b] = fmaxf_(0.0f, level - s.lvl[i][b]);
                    prise[b] = fmaxf_(0.0f, m2 - s.msq[i][b]) * s.per_hz[b];
                }
                if (rise[b] > s.hop_max[b]) s.hop_max[b] = rise[b];
                if (level > hop_top[b]) hop_top[b] = level;
            }
            sub_block(j0 + i, j0, n, rise, prise, s.lvl[i], thr, mag, mag_n);
        }
        for (int e = 0; e < s.n_live; ++e) {
            EventLive& l = s.live[e];
            for (int b = 0; b < nb; ++b)
                if ((l.span >> b) & 1u) l.top[b] = fmaxf_(l.top[b], hop_top[b]);
        }
        s.j += n;
        s.seen += n;
        for (int r = 0; r < kAvgRows; ++r) {   // the last EVENT_AVG - 1 band powers
            const int k = n - kAvgRows + r;
            float row[kEventsBands];
            for (int b = 0; b < nb; ++b) row[b] = k >= 0 ? spec.sub[k][s.band[b]] : s.p_hist[kAvgRows + k][b];
            std::memcpy(s.p_hist[r], row, sizeof(float) * kEventsBands);
        }
        for (int r = 0; r < ev::EVENT_LAG; ++r) {   // the last EVENT_LAG levels
            std::memmove(s.lvl[r], s.lvl[n + r], sizeof(float) * kEventsBands);
            std::memmove(s.msq[r], s.msq[n + r], sizeof(float) * kEventsBands);
        }
        for (int b = 0; b < nb; ++b) last_level[b] = s.lvl[ev::EVENT_LAG - 1][b];
    }
    ring(mag, mag_n, last_level, s.j - 1);
    ++s.hop;
}

bool Events::matches(const EventLive& e, int lo, int hi, const int* idx, int n_idx, int64_t j) const {
    const EventsState& s = s_;
    if (j - e.last_rise_j > s.glide_subs) return false;
    const int down = ev::EVENT_GLIDE_BANDS, up = ev::EVENT_GLIDE_BANDS;
    if (hi < e.lo - down || lo > e.hi + up) return false;
    if (!e.fired) return true;
    // the strike's own energy reaching bins slower than its span's
    int outside = 0;
    bool all_in = true;
    for (int k = 0; k < n_idx; ++k) {
        const int b = idx[k];
        if (b >= e.lo && b <= e.hi) continue;
        ++outside;
        const int delay = s.delay_subs[b] - e.ref;
        const int allow = (delay > 0 ? delay : 0) + ev::EVENT_AVG;
        if (!(j - e.peak_j <= allow)) all_in = false;
    }
    if (outside > 0 && all_in) return true;
    if (lo < e.lo - down || hi > e.hi + up) return false;
    bool inside = false;
    for (int k = 0; k < n_idx; ++k)
        if (idx[k] >= e.lo && idx[k] <= e.hi) inside = true;
    if (inside) return !e.quiet || j - e.peak_j < s.gap_subs;   // still rising, or a flam; once quiet, a new note
    return true;                                                // a rise only in the margin: the partial moving on
}

void Events::merge_attacks() {
    EventsState& s = s_;
    int unfired[kEventsLiveMax];
    int n_unfired = 0;
    for (int i = 0; i < s.n_live; ++i)
        if (!s.live[i].fired) unfired[n_unfired++] = i;
    bool any = false;
    for (int k = 0; k < n_unfired; ++k) {
        EventLive& old = s.live[unfired[k]];
        for (int m = k + 1; m < n_unfired; ++m) {
            EventLive& e = s.live[unfired[m]];
            if (e.dead || old.dead) continue;
            if (e.hi < old.lo - ev::EVENT_GLIDE_BANDS || e.lo > old.hi + ev::EVENT_GLIDE_BANDS) continue;
            if (e.lo < old.lo) old.lo = e.lo;
            if (e.hi > old.hi) old.hi = e.hi;
            if (e.peak > old.peak) {
                old.peak = e.peak;
                old.peak_j = e.peak_j;
            }
            if (e.born_j < old.born_j) old.born_j = e.born_j;
            if (e.last_rise_j > old.last_rise_j) old.last_rise_j = e.last_rise_j;
            old.quiet = old.quiet && e.quiet;
            for (int b = 0; b < s_.n_bands; ++b) {
                old.rose[b] += e.rose[b];
                if (!((old.span >> b) & 1u) && ((e.span >> b) & 1u)) old.base[b] = e.base[b];
                old.top[b] = fmaxf_(old.top[b], e.top[b]);
            }
            old.span |= e.span;
            if (e.took > 0.0f) old.took = fmaxf_(old.took, e.took);
            e.dead = true;
            any = true;
        }
    }
    if (!any) return;
    int w = 0;
    for (int i = 0; i < s.n_live; ++i)
        if (!s.live[i].dead) s.live[w++] = s.live[i];
    s.n_live = w;
}

void Events::sub_block(int64_t j, int64_t j0, int n, const float* r, const float* prise, const float* before,
                       const float* thr, const float* mag, int mag_n) {
    EventsState& s = s_;
    const int nb = s.n_bands;
    for (int i = 0; i < s.n_live; ++i) s.live[i].took = 0.0f;
    float top = 0.0f;
    for (int b = 0; b < nb; ++b) top = fmaxf_(top, r[b]);
    if (top > 0.0f) {
        int ridx[kEventsBands], n_r = 0;
        for (int b = 0; b < nb; ++b)
            if (r[b] > thr[b] && r[b] >= ev::EVENT_MASK * top) ridx[n_r++] = b;
        for (int g0 = 0; g0 < n_r;) {   // groups: runs of rising bands at most EVENT_JOIN_GAP non-rising bands apart
            int g1 = g0 + 1;
            while (g1 < n_r && ridx[g1] - ridx[g1 - 1] <= ev::EVENT_JOIN_GAP + 1) ++g1;
            const int* idx = ridx + g0;
            const int n_idx = g1 - g0;
            g0 = g1;
            const int lo = idx[0], hi = idx[n_idx - 1];
            float energy = 0.0f;
            for (int k = 0; k < n_idx; ++k) energy += r[idx[k]];
            energy /= static_cast<float>(n_idx);
            int at = -1;
            for (int e = 0; e < s.n_live; ++e) {
                if (matches(s.live[e], lo, hi, idx, n_idx, j)) {
                    at = e;
                    break;
                }
            }
            if (at < 0) {
                if (s.n_live == kEventsLiveMax) {   // full: the oldest fired one makes room, else the group is refused
                    int victim = -1;
                    for (int e = 0; e < s.n_live; ++e)
                        if (s.live[e].fired) {
                            victim = e;
                            break;
                        }
                    if (victim < 0) {
                        ++s.lost;
                        continue;
                    }
                    remove_live(victim);
                }
                EventLive& e = s.live[s.n_live++];
                std::memset(&e, 0, sizeof(e));
                e.lo = lo;
                e.hi = hi;
                e.born_j = e.peak_j = e.last_rise_j = j;
                e.peak = energy;
                for (int k = 0; k < kEventsBands; ++k) e.top[k] = -kInf;
                at = s.n_live - 1;
            } else {
                EventLive& e = s.live[at];
                if (lo < e.lo) e.lo = lo;
                if (hi > e.hi) e.hi = hi;
                e.last_rise_j = j;
                e.quiet = false;
                if (!e.fired && energy > e.peak) {
                    e.peak = energy;
                    e.peak_j = j;
                }
            }
            EventLive& e = s.live[at];
            if (!e.fired)   // where it sits: its attack's whole rise (a bank's high bins answer first)
                for (int k = 0; k < n_idx; ++k) e.rose[idx[k]] += prise[idx[k]];
            for (int k = lo; k <= hi; ++k) {   // the span's bands new to it: their level before
                if (!((e.span >> k) & 1u)) {
                    e.span |= 1u << k;
                    e.base[k] = before[k];
                }
            }
            e.took = fmaxf_(e.took, energy);
        }
        merge_attacks();
    }
    for (int i = 0; i < s.n_live;) {
        EventLive& e = s.live[i];
        if (!(e.took > 0.0f)) e.quiet = true;
        int wait = s.delay_subs[e.lo] - s.delay_subs[e.hi];
        wait = wait > 1 ? wait : 1;
        wait = wait < s.spread_subs ? wait : s.spread_subs;
        if (!e.fired && j - e.peak_j >= wait && e.took <= e.peak) {
            const float age_s = static_cast<float>(static_cast<double>(n - 1 - (e.peak_j - j0)) * s.sub_s);
            const int before_n = s.n_live;
            fire(i, mag, mag_n, thr, age_s, j);
            if (s.n_live < before_n) continue;   // it did not count and was dropped: the next one is at i
        }
        ++i;
    }
}

bool Events::fire(int at, const float* mag, int mag_n, const float* thr, float age_s, int64_t j_now) {
    EventsState& s = s_;
    EventLive& e = s.live[at];
    e.fired = true;
    e.fired_hop = s.hop;
    float t = 0.0f, run = 0.0f;
    for (int b = e.lo; b <= e.hi; ++b) {
        t += thr[b];
        run = fmaxf_(run, s.peak[b]);
    }
    t /= static_cast<float>(e.hi - e.lo + 1);
    run = fmaxf_(run, e.peak);   // the ticks' rule: the running peak includes this one
    const float strength = clip01((e.peak - t) / fmaxf_(run - t, ev::EVENT_MIN_SPAN * t));
    if (strength < ev::EVENT_MIN_STRENGTH) {
        remove_live(at);
        return false;
    }
    for (int b = e.lo; b <= e.hi; ++b) s.peak[b] = fmaxf_(s.peak[b], e.peak);
    e.strength = strength;
    e.ringing = true;
    e.sharp = clip01(1.0f - static_cast<float>(e.peak_j - e.born_j) / static_cast<float>(ev::EVENT_SOFT_SUBS));
    // a slow bin has made only (time since the attack) / (its bank delay) of its rise by now: weighed as its whole rise
    double wsum = 0.0, wlog = 0.0;
    const double since = static_cast<double>(j_now - e.born_j + 1) * s.sub_s;
    for (int b = 0; b < s.n_bands; ++b) {
        double scale = s.delay_s[b] / since;
        if (scale < 1.0) scale = 1.0;
        const double w = static_cast<double>(e.rose[b]) * scale;
        wsum += w;
        wlog += w * s.log_f[b];
    }
    if (wsum > 0.0) {
        e.at = static_cast<float>(x_of_hz(std::exp(wlog / wsum)));
    } else {
        float x = 0.0f;
        for (int b = e.lo; b <= e.hi; ++b) x += s.x[b];
        e.at = x / static_cast<float>(e.hi - e.lo + 1);
    }
    e.width = fmaxf_(0.0f, s.x_hi[e.hi] - s.x_lo[e.lo]);
    e.ref = s.delay_subs[e.lo];
    ++s.events_total;
    if (e.at < 1.0f / 3.0f && strength > s.kick) s.kick = strength;
    int bands[kEventsBands], n_b = 0;
    for (int b = e.lo; b <= e.hi; ++b) bands[n_b++] = b;
    push_event(Event{e.at, e.width, strength, e.sharp, flatness_of(mag, mag_n, bands, n_b), age_s, 0.0f});
    return true;
}

float Events::flatness_of(const float* mag, int mag_n, const int* bands, int n_bands) const {
    const EventsState& s = s_;
    // each bin's power against its own band's mean, then geometric / arithmetic mean over all of them
    float log_sum = 0.0f, sum = 0.0f;
    int count = 0;
    for (int k = 0; k < n_bands; ++k) {
        const int b = bands[k];
        const int a = s.start[b], z = s.end[b] < mag_n ? s.end[b] : mag_n;
        if (z <= a) continue;
        float pw[kResMaxBins];
        float mean = 0.0f;
        for (int i = a; i < z; ++i) {
            pw[i - a] = mag[i] * mag[i] + 1e-12f;
            mean += pw[i - a];
        }
        mean /= static_cast<float>(z - a);
        for (int i = a; i < z; ++i) {
            const float p = pw[i - a] / mean + 1e-12f;
            log_sum += std::log(p);
            sum += p;
            ++count;
        }
    }
    if (count == 0) return 1.0f;
    return std::exp(log_sum / static_cast<float>(count)) / (sum / static_cast<float>(count));
}

void Events::ring(const float* mag, int mag_n, const float* level, int64_t j_now) {
    EventsState& s = s_;
    const int nb = s.n_bands;
    for (int i = 0; i < s.n_live; ++i) {
        EventLive& e = s.live[i];
        if (!e.ringing) continue;
        int bands[kEventsBands], n_b = 0, n_span = 0;
        for (int b = 0; b < nb; ++b) {
            if (!((e.span >> b) & 1u)) continue;
            ++n_span;
            if (level[b] >= e.base[b] + ev::EVENT_RING_OVER && level[b] >= e.top[b] - ev::EVENT_RING_DROP) bands[n_b++] = b;
        }
        const int64_t ring_j = j_now - e.peak_j;
        if (n_b == 0 || ring_j > s.ring_max_subs) {
            e.ringing = false;
            continue;
        }
        if (e.fired_hop == s.hop) continue;
        const float flat = flatness_of(mag, mag_n, bands, n_b);
        const float gate = clip01((flat - ev::EVENT_FLAT_LO) / (ev::EVENT_FLAT_HI - ev::EVENT_FLAT_LO));
        float left = 0.0f;
        for (int k = 0; k < n_b; ++k) {
            const int b = bands[k];
            left += clip01((level[b] - e.base[b]) / fmaxf_(e.top[b] - e.base[b], 1e-9f));
        }
        left /= static_cast<float>(n_b);
        const float amount = e.strength * left * static_cast<float>(n_b) / static_cast<float>(n_span) * gate;
        if (amount > 0.0f)   // a tone's partials (gate 0) ring on, but top nothing up
            push_event(Event{e.at, e.width, amount, e.sharp, flat, 0.0f, static_cast<float>(static_cast<double>(ring_j) * s.sub_s)});
    }
    const int keep = s.glide_subs > s.gap_subs ? s.glide_subs : s.gap_subs;
    int w = 0;
    for (int i = 0; i < s.n_live; ++i) {
        const EventLive& e = s.live[i];
        if (!e.fired || e.ringing || j_now - e.last_rise_j <= keep) {
            if (w != i) s.live[w] = s.live[i];
            ++w;
        }
    }
    s.n_live = w;
    while (s.n_live > kMaxEvents) {
        int victim = 0;
        for (int i = 0; i < s.n_live; ++i)
            if (s.live[i].fired) {
                victim = i;
                break;
            }
        remove_live(victim);
    }
}

}  // namespace prph
