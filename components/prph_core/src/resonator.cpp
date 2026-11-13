#include "prph/resonator.h"

#include <cmath>
#include <cstring>
#include <limits>

namespace prph {

namespace {
namespace rs = resonator;
constexpr double kPi = 3.14159265358979323846;

// |H(e^{iw})|^2 of one bin (resonator._response_sq): g (x the DC zero) / (1 - p e^{-iw})^2
double response_sq(double p_re, double p_im, double g, bool zero, double dc_gain, double w) {
    const double z_re = std::cos(w), z_im = -std::sin(w);  // e^{-iw}
    const double num = g * (zero ? dc_gain * std::hypot(1.0 - z_re, -z_im) : 1.0);
    const double d_re = 1.0 - (p_re * z_re - p_im * z_im), d_im = -(p_re * z_im + p_im * z_re);
    const double den = d_re * d_re + d_im * d_im;  // |1 - p z|^2
    const double h = num / den;
    return h * h;
}

// resonator.design's integers at one rate; false for a rate it refuses.
struct Layout {
    int hop = 0, n_stages = 0, n_sub = 0, sub_len = 0, n_air = 0, n_bins = 0;
};

bool design_layout(int rate, Layout& l) {
    const double r = static_cast<double>(rate);
    const double hop_exact = r * rs::RES_HOP_S_F64;
    const int hop = static_cast<int>(std::lround(hop_exact));
    if (rate <= 0 || std::fabs(hop - hop_exact) > 1e-6 || r / 2.0 <= static_cast<double>(rs::RES_HI_HZ)) return false;
    l = Layout{};
    l.hop = hop;
    l.n_air = r / 2.0 >= static_cast<double>(rs::RES_AIR_HI_HZ) ? rs::RES_AIR_BINS : 0;
    l.n_bins = rs::RES_BINS + l.n_air;
    int m_max = 0;  // resonator.stage_count
    while (r / std::ldexp(1.0, m_max + 1) >= static_cast<double>(rs::RES_STAGE_MIN_HZ)) ++m_max;
    l.n_stages = m_max + 1;
    if (l.n_stages > kResMaxStages) return false;
    for (int n = 1; n <= hop; ++n) {  // resonator.sub_blocks: the fewest equal ones, each at most RES_SUB_MAX_S
        if (hop % n == 0 && static_cast<double>(hop) / n <= rs::RES_SUB_MAX_S_F64 * r + 1e-9) {
            l.n_sub = n;
            break;
        }
    }
    l.sub_len = hop / l.n_sub;
    return true;
}

double bin_hz(int k) {
    const double lo = rs::RES_LO_HZ, hi = rs::RES_HI_HZ;
    return lo * std::pow(hi / lo, static_cast<double>(k) / (rs::RES_BINS - 1));
}

// One bin of the design table (a row of ResDesign).
struct Bin {
    double hz, delay_s;  // the centre and the envelope's mean delay 2 / ((1 - r) fs), in double (resonator.Design.delay_s)
    float f, fs, p_re, p_im, g, rho;
    int stage, sub_band;
    bool dc_zero, if_bin;
};

Bin design_bin(int rate, int n_stages, int k) {
    const double r = static_cast<double>(rate);
    const double q = rs::RES_Q;
    double edges[rs::RES_SUB_BANDS + 1];  // np.geomspace(RES_SUB_LO_HZ, RES_SUB_HI_HZ, RES_SUB_BANDS + 1)
    const double e_lo = rs::RES_SUB_LO_HZ, e_hi = rs::RES_SUB_HI_HZ;
    for (int j = 0; j <= rs::RES_SUB_BANDS; ++j)
        edges[j] = e_lo * std::pow(e_hi / e_lo, static_cast<double>(j) / rs::RES_SUB_BANDS);
    edges[0] = e_lo;
    edges[rs::RES_SUB_BANDS] = e_hi;
    const double f = bin_hz(k);
    int stage = 0;
    if (k < rs::RES_BINS) {
        for (int m = n_stages - 1; m > 0; --m) {
            if (f * (1.0 + static_cast<double>(rs::RES_SKIRT_BW) / q) <= rs::RES_STAGE_MARGIN_F64 * r / std::ldexp(1.0, m)) {
                stage = m;
                break;
            }
        }
    }
    const double fs = r / std::ldexp(1.0, stage);
    const double omr = kPi * f / (q * fs) / rs::RES_C2Z_WIDEN_F64;
    const double w = 2.0 * kPi * f / fs;
    const double p_re = (1.0 - omr) * std::cos(w), p_im = (1.0 - omr) * std::sin(w);
    const double g = omr * omr;
    const bool zero = f >= static_cast<double>(rs::RES_DC_ZERO_HZ);
    const double dc_gain = zero ? 1.0 / std::hypot(1.0 - std::cos(w), std::sin(w)) : 1.0;
    int band = -1;
    if (f >= e_lo && f < e_hi) {
        for (int j = 0; j < rs::RES_SUB_BANDS; ++j)
            if (edges[j] <= f) band = j;
    }
    Bin b;
    b.hz = f;
    b.delay_s = 2.0 / (omr * fs);
    b.f = static_cast<float>(f);
    b.stage = stage;
    b.fs = static_cast<float>(fs);
    b.p_re = static_cast<float>(p_re);
    b.p_im = static_cast<float>(p_im);
    b.g = static_cast<float>(g * dc_gain);
    b.rho = static_cast<float>(response_sq(p_re, p_im, g, zero, dc_gain, -w) / response_sq(p_re, p_im, g, zero, dc_gain, w));
    b.dc_zero = zero;
    b.if_bin = f >= static_cast<double>(rs::RES_IF_LO_HZ) && f <= static_cast<double>(rs::RES_IF_HI_HZ);
    b.sub_band = band;
    return b;
}
}  // namespace

float res_bin_hz(int k) { return static_cast<float>(bin_hz(k)); }

bool res_layout(int rate, ResLayout& out) {
    Layout l;
    if (!design_layout(rate, l)) return false;
    out = ResLayout{l.hop, l.n_stages, l.n_sub, l.sub_len, l.n_air, l.n_bins};
    return true;
}

bool res_bin_info(int rate, int k, ResBinInfo& out) {
    Layout l;
    if (!design_layout(rate, l) || k < 0 || k >= l.n_bins) return false;
    const Bin b = design_bin(rate, l.n_stages, k);
    out = ResBinInfo{b.hz, b.delay_s, b.stage, b.sub_band};
    return true;
}

bool res_design(int rate, ResDesign& d) {
    Layout l;
    if (!design_layout(rate, l)) return false;
    d = ResDesign{};
    d.rate = rate;
    d.hop = l.hop;
    d.n_stages = l.n_stages;
    d.n_sub = l.n_sub;
    d.sub_len = l.sub_len;
    d.n_air = l.n_air;
    d.n_bins = l.n_bins;
    for (int k = 0; k < d.n_bins; ++k) {
        const Bin b = design_bin(rate, d.n_stages, k);
        d.f[k] = b.f;
        d.stage[k] = b.stage;
        d.fs[k] = b.fs;
        d.p_re[k] = b.p_re;
        d.p_im[k] = b.p_im;
        d.g[k] = b.g;
        d.rho[k] = b.rho;
        d.dc_zero[k] = b.dc_zero;
        d.if_bin[k] = b.if_bin;
        d.sub_band[k] = b.sub_band;
    }
    for (int m = 0; m < d.n_stages; ++m) {  // the stages never interleave: higher bins never run slower
        d.stage_lo[m] = d.n_bins;
        d.stage_hi[m] = 0;
        for (int k = 0; k < d.n_bins; ++k) {
            if (d.stage[k] != m) continue;
            if (k < d.stage_lo[m]) d.stage_lo[m] = k;
            d.stage_hi[m] = k + 1;
        }
    }
    for (int i = 0; i < 4; ++i) d.halfband[i] = rs::RES_HALFBAND[i];
    return true;
}

void mic_curve_at(const float* curve, int n_bands, float lo_hz, float hi_hz, const float* hz, int n, float* out) {
    const float log_lo = std::log(lo_hz);
    const float step = (std::log(hi_hz) - log_lo) / static_cast<float>(n_bands);
    for (int b = 0; b < n; ++b) {
        const float pos = (std::log(std::fmax(hz[b], 1e-9f)) - log_lo) / step - 0.5f;
        float db;
        if (pos <= 0.0f) {
            db = 20.0f * std::log10(std::fmax(curve[0], 1e-12f));
        } else if (pos >= static_cast<float>(n_bands - 1)) {
            db = 20.0f * std::log10(std::fmax(curve[n_bands - 1], 1e-12f));
        } else {
            const int k = static_cast<int>(pos);
            const float frac = pos - static_cast<float>(k);
            const float d0 = 20.0f * std::log10(std::fmax(curve[k], 1e-12f));
            const float d1 = 20.0f * std::log10(std::fmax(curve[k + 1], 1e-12f));
            db = d0 + (d1 - d0) * frac;
        }
        out[b] = std::pow(10.0f, db / 20.0f);
    }
}

void Resonators::set_gain(float gain) {
    if (!(gain > 0.0f) || gain == gain_) return;
    const double r = static_cast<double>(gain) / static_cast<double>(gain_);
    for (int k = 0; k < n_bins_; ++k) {
        rg_[k] = static_cast<float>(static_cast<double>(rg_[k]) * r);
        band_w_[k] = static_cast<float>(static_cast<double>(band_w_[k]) * r * r);
    }
    gain_ = gain;
}

void Resonators::set_readout(const float* curve, float gain) {
    gain_ = gain;
    int in_band[kResSubBands] = {};
    for (int k = 0; k < n_bins_; ++k)
        if (sub_band_[k] >= 0) ++in_band[sub_band_[k]];
    for (int k = 0; k < n_bins_; ++k) {
        const double c = curve != nullptr ? static_cast<double>(curve[k]) : 1.0;
        rg_[k] = static_cast<float>(static_cast<double>(rs::RES_MAG_SCALE) * static_cast<double>(gain) * c);
        band_w_[k] = sub_band_[k] >= 0
                         ? static_cast<float>(static_cast<double>(rg_[k]) * static_cast<double>(rg_[k]) /
                                              in_band[sub_band_[k]])
                         : 0.0f;
    }
}

bool Resonators::init(int rate, const float* curve, float gain) {
    Layout l;
    if (!design_layout(rate, l)) return false;
    rate_ = rate;
    n_stages_ = l.n_stages;
    sub_len_ = l.sub_len;
    n_air_ = l.n_air;
    n_bins_ = l.n_bins;
    if_lo_ = if_hi_ = 0;
    bool dc[kResMaxBins], ifb[kResMaxBins];
    for (int k = 0; k < n_bins_; ++k) {  // the design bin by bin: only what the loop and the readout read is kept
        const Bin b = design_bin(rate, n_stages_, k);
        p_re_[k] = b.p_re;
        p_im_[k] = b.p_im;
        g_[k] = b.g;
        stage_[k] = static_cast<int8_t>(b.stage);
        sub_band_[k] = static_cast<int8_t>(b.sub_band);
        dc[k] = b.dc_zero;
        ifb[k] = b.if_bin;
        if (b.if_bin) {
            if (if_hi_ == 0) if_lo_ = k;
            if (if_hi_ != 0 && if_hi_ != k) return false;  // not one run
            if (k - if_lo_ >= kResIfBins) return false;
            if_hi_ = k + 1;
            rho_p_[k - if_lo_] = static_cast<float>(1.0 + static_cast<double>(b.rho));
            rho_m_[k - if_lo_] = static_cast<float>(1.0 - static_cast<double>(b.rho));
        }
    }
    for (int m = 0; m < n_stages_; ++m) {
        const float fs = static_cast<float>(static_cast<double>(rate) / std::ldexp(1.0, m));
        fs_2pi_[m] = static_cast<float>(static_cast<double>(fs) / (2.0 * kPi));
    }
    set_readout(curve, gain);
    for (int m = 0; m < n_stages_; ++m) {  // each stage's bins in runs of one input (DC zero or not) and one IF
        n_seg_[m] = 0;
        for (int k = 0; k < n_bins_; ++k) {  // a stage's bins are one run (the stages never interleave)
            if (stage_[k] != m) continue;
            Segment* last = n_seg_[m] > 0 ? &seg_[m][n_seg_[m] - 1] : nullptr;
            if (last != nullptr && last->hi == k && last->dc == dc[k] && last->ifb == ifb[k]) {
                last->hi = static_cast<uint8_t>(k + 1);
            } else {
                if (n_seg_[m] == 6 || (last != nullptr && last->hi != k)) return false;
                seg_[m][n_seg_[m]++] = Segment{static_cast<uint8_t>(k), static_cast<uint8_t>(k + 1), dc[k], ifb[k]};
            }
        }
    }
    restart();
    return true;
}

void Resonators::restart() {
    for (int k = 0; k < kResMaxBins; ++k) {
        a_re_[k] = a_im_[k] = y_re_[k] = y_im_[k] = 0.0f;
        hop_acc_[k] = sub_acc_[k] = 0.0f;
        mag_[k] = 0.0f;
    }
    for (float& v : raw_pow_) v = 0.0f;
    for (int j = 0; j < kResIfBins; ++j) xc_re_[j] = xc_im_[j] = ifreq_[j] = 0.0f;
    for (int m = 0; m < kResMaxStages; ++m) {
        x_prev_[m] = 0.0f;
        hop_cnt_[m] = sub_cnt_[m] = 0;
    }
    for (int m = 0; m < kResMaxStages - 1; ++m) {
        hb_[m][0] = hb_[m][1] = Branch{0.0f, 0.0f, 0.0f};
        held_[m] = 0.0f;
    }
    n_ = 0;
    sub_pos_ = 0;
    sq_ = sq_prev_ = 0.0f;
    sq_n_ = sq_prev_n_ = 0;
    n_subs_ = 0;
    dropped_ = 0;
}

template <bool kIF>
void Resonators::update(int lo, int hi, float u) {
    const int off = if_lo_;  // the IF segments lie inside [if_lo, if_hi): xc index k - if_lo (member arrays, so no alias)
    for (int k = lo; k < hi; ++k) {
        const float pr = p_re_[k], pi = p_im_[k];
        const float ar = a_re_[k], ai = a_im_[k];
        const float nar = pr * ar - pi * ai + g_[k] * u;
        const float nai = pr * ai + pi * ar;
        const float yr = y_re_[k], yi = y_im_[k];
        const float nyr = pr * yr - pi * yi + nar;
        const float nyi = pr * yi + pi * yr + nai;
        a_re_[k] = nar;
        a_im_[k] = nai;
        y_re_[k] = nyr;
        y_im_[k] = nyi;
        const float pw = nyr * nyr + nyi * nyi;
        hop_acc_[k] += pw;
        sub_acc_[k] += pw;
        if (kIF) {  // y[n] conj(y[n-1])
            xc_re_[k - off] += nyr * yr + nyi * yi;
            xc_im_[k - off] += nyi * yr - nyr * yi;
        }
    }
}

void Resonators::stage_in(int m, float v) {
    const float dv = v - x_prev_[m];
    x_prev_[m] = v;
    ++hop_cnt_[m];
    ++sub_cnt_[m];
    for (int s = 0; s < n_seg_[m]; ++s) {
        const Segment& g = seg_[m][s];
        if (g.ifb) {
            update<true>(g.lo, g.hi, g.dc ? dv : v);
        } else {
            update<false>(g.lo, g.hi, g.dc ? dv : v);
        }
    }
}

void Resonators::close_sub() {
    float row[kResSubBands] = {};
    for (int k = 0; k < n_bins_; ++k) {
        if (sub_band_[k] >= 0) {
            const int cnt = sub_cnt_[stage_[k]];
            row[sub_band_[k]] += sub_acc_[k] / static_cast<float>(cnt > 0 ? cnt : 1) * band_w_[k];
        }
        sub_acc_[k] = 0.0f;
    }
    for (int m = 0; m < n_stages_; ++m) sub_cnt_[m] = 0;
    if (n_subs_ == kResMaxSub) {  // keep the latest
        std::memmove(subs_[0], subs_[1], sizeof(float) * kResSubBands * (kResMaxSub - 1));
        --n_subs_;
        ++dropped_;
    }
    std::memcpy(subs_[n_subs_++], row, sizeof row);
}

void Resonators::feed(const float* x, size_t n) {
    constexpr float c0a = rs::RES_HALFBAND[0], c0b = rs::RES_HALFBAND[2];  // branch 0
    constexpr float c1a = rs::RES_HALFBAND[1], c1b = rs::RES_HALFBAND[3];  // branch 1
    for (size_t i = 0; i < n; ++i) {
        float v = x[i];
        sq_ += v * v;
        ++sq_n_;
        stage_in(0, v);
        int64_t idx = n_;  // v's index at its stage
        for (int m = 1; m < n_stages_; ++m) {
            const bool odd = (idx & 1) != 0;
            Branch& b = hb_[m - 1][odd ? 1 : 0];
            const float ca = odd ? c1a : c0a, cb = odd ? c1b : c0b;
            const float s0 = ca * (v - b.s0) + b.in;
            const float s1 = cb * (s0 - b.s1) + b.s0;
            b.in = v;
            b.s0 = s0;
            b.s1 = s1;
            if (odd) {
                held_[m - 1] = s1;
                break;
            }
            v = 0.5f * (s1 + held_[m - 1]);
            idx >>= 1;
            stage_in(m, v);
        }
        ++n_;
        if (++sub_pos_ == sub_len_) {
            sub_pos_ = 0;
            close_sub();
        }
    }
}

double Resonators::enbw_hz(int k) const {
    if (k < 0 || k >= n_bins_) return 0.0;
    const int m = stage_[k];
    bool dc = false;  // the bin's input: the stage's sample, or on the DC-zero bins its difference
    for (int s = 0; s < n_seg_[m]; ++s)
        if (k >= seg_[m][s].lo && k < seg_[m][s].hi) dc = seg_[m][s].dc;
    // update()'s loop on one bin, fed the (differenced) unit impulse. Once the input has stopped, a and y run on as
    // a[n+j] = p^j a[n] and y[n+j] = p^j (y[n] + j a[n]), so with rho = |p|^2 the energy still to come is at most
    // 2 (|y|^2 rho / (1 - rho) + |a|^2 rho (1 + rho) / (1 - rho)^3): the loop stops once that is under 1e-7 of the sum.
    // Float steps (the loop's own arithmetic), summed in blocks of 256 into a double and tested at each block's end.
    const float pr = p_re_[k], pi = p_im_[k], g = g_[k];
    const double dpr = pr, dpi = pi;
    const double rho = dpr * dpr + dpi * dpi;
    const double c_y = 2.0 * rho / (1.0 - rho);
    const double c_a = 2.0 * rho * (1.0 + rho) / ((1.0 - rho) * (1.0 - rho) * (1.0 - rho));
    float ar = 0.0f, ai = 0.0f, yr = 0.0f, yi = 0.0f;
    float block = 0.0f;
    double sum = 0.0;
    for (long n = 0; n < (1L << 22); ++n) {
        const float u = n == 0 ? 1.0f : (dc && n == 1 ? -1.0f : 0.0f);
        const float nar = pr * ar - pi * ai + g * u;
        const float nai = pr * ai + pi * ar;
        const float nyr = pr * yr - pi * yi + nar;
        const float nyi = pr * yi + pi * yr + nai;
        ar = nar;
        ai = nai;
        yr = nyr;
        yi = nyi;
        block += yr * yr + yi * yi;
        if ((n & 255) != 255) continue;
        sum += static_cast<double>(block);
        block = 0.0f;
        const double tail = c_y * static_cast<double>(yr * yr + yi * yi) + c_a * static_cast<double>(ar * ar + ai * ai);
        if (tail < 1e-7 * sum) break;
    }
    sum += static_cast<double>(block);
    return static_cast<double>(rate_) / std::ldexp(1.0, m) * sum;
}

void Resonators::read(ResSpectrum& out) {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (int k = 0; k < n_bins_; ++k) {
        const int cnt = hop_cnt_[stage_[k]];
        if (cnt > 0) {
            const float pw = hop_acc_[k] / static_cast<float>(cnt);
            if (k < kResBins) raw_pow_[k] = pw;
            mag_[k] = rg_[k] * std::sqrt(pw);
        }
        hop_acc_[k] = 0.0f;
    }
    for (int k = if_lo_; k < if_hi_; ++k) {
        const int j = k - if_lo_;
        if (hop_cnt_[stage_[k]] > 0) {
            const float w = xc_re_[j] == 0.0f && xc_im_[j] == 0.0f
                                ? 0.0f
                                : std::atan2(xc_im_[j] * rho_p_[j], xc_re_[j] * rho_m_[j]);
            ifreq_[j] = w * fs_2pi_[stage_[k]];
        }
        xc_re_[j] = xc_im_[j] = 0.0f;
    }
    for (int k = 0; k < kResBins; ++k) {
        out.mag[k] = mag_[k];
        out.ifreq[k] = k >= if_lo_ && k < if_hi_ ? ifreq_[k - if_lo_] : nan;
    }
    out.n_air = n_air_;
    for (int k = 0; k < n_air_; ++k) out.air[k] = mag_[kResBins + k];
    const int n = sq_n_ + sq_prev_n_;
    const float rms = n > 0 ? gain_ * std::sqrt((sq_ + sq_prev_) / static_cast<float>(n)) : 0.0f;
    out.rms_db = 20.0f * std::log10(rms + 1e-9f);
    out.sub = subs_;
    out.n_sub = n_subs_;
    n_subs_ = 0;
    sq_prev_ = sq_;
    sq_prev_n_ = sq_n_;
    sq_ = 0.0f;
    sq_n_ = 0;
    for (int m = 0; m < n_stages_; ++m) hop_cnt_[m] = 0;

    // the flush
    const float flush = rs::RES_FLUSH;
    for (int k = 0; k < n_bins_; ++k) {
        if (y_re_[k] * y_re_[k] + y_im_[k] * y_im_[k] < flush && a_re_[k] * a_re_[k] + a_im_[k] * a_im_[k] < flush)
            a_re_[k] = a_im_[k] = y_re_[k] = y_im_[k] = 0.0f;
    }
    for (int m = 0; m < n_stages_ - 1; ++m) {
        for (Branch& b : hb_[m]) {
            if (b.in * b.in < flush) b.in = 0.0f;
            if (b.s0 * b.s0 < flush) b.s0 = 0.0f;
            if (b.s1 * b.s1 < flush) b.s1 = 0.0f;
        }
        if (held_[m] * held_[m] < flush) held_[m] = 0.0f;
    }
}

}  // namespace prph
