// prph_run -- the desktop runner for the parity harness.
//   prph_run INPUT [--f32] [--out FILE] [--hz 25] [--n-virtual 144] [--n-leds 144]
// INPUT is mono 22.05 kHz audio: 16-bit little-endian PCM (converted x / 32768.0f), or raw float32 with --f32.
// Writes JSONL (stdout by default): one {"k":"a",...} line per analysis frame with every Features field, and
// two {"k":"d",...} lines per analysis frame (50 fps draw) with the finished frame's SHA-1 and first 8 pixels.
// The tool uses stdio; the core library itself never does.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "prph/buffers.h"
#include "prph/core.h"
#include "prph/interpolator.h"
#include "prph/output.h"
#include "sha1.h"

namespace {

using prph::Features;

void put_arr(std::FILE* f, const char* name, const float* v, int n) {
    std::fprintf(f, ",\"%s\":[", name);
    for (int i = 0; i < n; ++i) std::fprintf(f, "%s%.9g", i ? "," : "", static_cast<double>(v[i]));
    std::fputc(']', f);
}

void put_rows(std::FILE* f, const char* name, const float* v, int rows, int cols) {
    std::fprintf(f, ",\"%s\":[", name);
    for (int r = 0; r < rows; ++r) {
        std::fprintf(f, "%s[", r ? "," : "");
        for (int c = 0; c < cols; ++c) std::fprintf(f, "%s%.9g", c ? "," : "", static_cast<double>(v[r * cols + c]));
        std::fputc(']', f);
    }
    std::fputc(']', f);
}

void put_f(std::FILE* f, const char* name, float v) { std::fprintf(f, ",\"%s\":%.9g", name, static_cast<double>(v)); }
void put_b(std::FILE* f, const char* name, bool v) { std::fprintf(f, ",\"%s\":%s", name, v ? "true" : "false"); }

void write_analysis(std::FILE* f, int index, const Features& x) {
    std::fprintf(f, "{\"k\":\"a\",\"i\":%d", index);
    put_arr(f, "levels", x.levels, 3);
    put_f(f, "beat", x.beat);
    put_f(f, "onset", x.onset);
    put_f(f, "hit", x.hit);
    put_f(f, "mood", x.mood);
    put_f(f, "bpm", x.bpm);
    put_f(f, "confidence", x.confidence);
    put_f(f, "phase", x.phase);
    put_f(f, "loud", x.loud);
    put_f(f, "t", x.t);
    put_arr(f, "lift", x.lift, 3);
    put_rows(f, "ticks", &x.ticks[0][0], x.n_ticks, 2);
    put_rows(f, "echoes", &x.echoes[0][0], x.n_echoes, 2);
    put_f(f, "entrance", x.entrance);
    put_f(f, "crash", x.crash);
    put_f(f, "kick", x.kick);
    put_arr(f, "pulse", x.pulse, 3);
    put_f(f, "perc_share", x.perc_share);
    put_f(f, "key_hue", x.key_hue);
    put_f(f, "key_turn", x.key_turn);
    put_f(f, "key_conf", x.key_conf);
    put_f(f, "chord_turn", x.chord_turn);
    put_b(f, "colour_clock", x.colour_clock);
    put_f(f, "tonal", x.tonal);
    put_f(f, "centroid", x.centroid);
    put_f(f, "theory", x.theory);
    put_f(f, "warmth", x.warmth);
    put_f(f, "tension", x.tension);
    put_f(f, "lock", x.lock);
    put_f(f, "nudge", x.nudge);
    put_f(f, "sigma", x.sigma);
    put_f(f, "bar_pos", x.bar_pos);
    put_f(f, "bar_conf", x.bar_conf);
    put_rows(f, "beats", &x.beats[0][0], x.n_beats, 3);
    std::fprintf(f, ",\"change_count\":%d", x.change_count);
    put_f(f, "change_period", x.change_period);
    put_f(f, "change_age", x.change_age);
    put_rows(f, "groove", &x.groove[0][0], x.n_groove, 3);
    put_f(f, "walk", x.walk);
    put_f(f, "walk_weight", x.walk_weight);
    put_f(f, "melody", x.melody);
    put_f(f, "melody_weight", x.melody_weight);
    put_f(f, "melody_note", x.melody_note);
    put_f(f, "melody_bend", x.melody_bend);
    put_b(f, "melody_pin", x.melody_pin);
    put_b(f, "melody_glow", x.melody_glow);
    put_b(f, "rainbow", x.rainbow);
    put_b(f, "change_coast", x.change_coast);
    put_f(f, "change_weight", x.change_weight);
    std::fputs("}\n", f);
}

bool read_samples(const char* path, bool f32, std::vector<float>& out) {
    std::FILE* in = std::fopen(path, "rb");
    if (in == nullptr) return false;
    if (f32) {
        float v;
        while (std::fread(&v, sizeof v, 1, in) == 1) out.push_back(v);
    } else {
        uint8_t b[2];
        while (std::fread(b, 1, 2, in) == 2) {
            const int16_t s = static_cast<int16_t>(static_cast<uint16_t>(b[0] | (b[1] << 8)));
            out.push_back(static_cast<float>(s) / 32768.0f);
        }
    }
    std::fclose(in);
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    const char* input = nullptr;
    const char* out_path = nullptr;
    bool f32 = false;
    prph::Config cfg;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--f32") == 0) {
            f32 = true;
        } else if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (std::strcmp(argv[i], "--hz") == 0 && i + 1 < argc) {
            cfg.analysis_hz = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--n-virtual") == 0 && i + 1 < argc) {
            cfg.n_virtual = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--n-leds") == 0 && i + 1 < argc) {
            cfg.n_leds[0] = std::atoi(argv[++i]);
        } else if (argv[i][0] != '-' && input == nullptr) {
            input = argv[i];
        } else {
            std::fprintf(stderr, "usage: prph_run INPUT [--f32] [--out FILE] [--hz N] [--n-virtual N] [--n-leds N]\n");
            return 2;
        }
    }
    if (input == nullptr || cfg.analysis_hz <= 0 || cfg.n_virtual < 1 || cfg.n_virtual > prph::kMaxVirtual ||
        cfg.n_leds[0] < 1 || cfg.n_leds[0] > prph::kMaxLeds) {
        std::fprintf(stderr, "usage: prph_run INPUT [--f32] [--out FILE] [--hz N] [--n-virtual N] [--n-leds N]\n");
        return 2;
    }
    std::vector<float> samples;
    if (!read_samples(input, f32, samples)) {
        std::fprintf(stderr, "prph_run: cannot read %s\n", input);
        return 1;
    }
    std::FILE* out = stdout;
    if (out_path != nullptr) {
        out = std::fopen(out_path, "wb");
        if (out == nullptr) {
            std::fprintf(stderr, "prph_run: cannot write %s\n", out_path);
            return 1;
        }
    }

    prph::Buffers* buf = static_cast<prph::Buffers*>(std::calloc(1, sizeof(prph::Buffers)));
    prph::Core core;
    prph::Interpolator interp;
    prph::output::Limiter limiter;
    limiter.max_ma = cfg.max_ma;
    limiter.ma_per_led = cfg.ma_per_led;
    limiter.idle_ma_per_led = cfg.idle_ma_per_led;
    core.init(cfg, *buf);

    const size_t hop = static_cast<size_t>(cfg.sample_rate / static_cast<float>(cfg.analysis_hz) + 0.5f);
    const float dt = 1.0f / static_cast<float>(cfg.analysis_hz);
    Features f;
    Features drawn;
    int index = 0;
    for (size_t pos = 0; pos + hop <= samples.size(); pos += hop, ++index) {
        core.feed(samples.data() + pos, hop);
        core.analyse(dt, f);
        interp.push(f.t, f);
        write_analysis(out, index, f);
        for (int half = 0; half < 2; ++half) {
            const float td = f.t - dt + dt * static_cast<float>(half + 1) / 2.0f;
            interp.at(td, drawn);
            core.render(drawn, cfg.n_virtual, cfg.mirror, buf->rgb);
            prph::output::finish(buf->rgb, cfg.n_virtual, cfg.n_leds[0], buf->gamma_lut, limiter, dt / 2.0f,
                                 buf->grb);
            prph::Sha1 sha;
            sha.update(buf->grb, static_cast<size_t>(cfg.n_leds[0]) * 3u);
            char hex[41];
            sha.hex_digest(hex);
            std::fprintf(out, "{\"k\":\"d\",\"i\":%d,\"sha1\":\"%s\",\"px\":[", index * 2 + half, hex);
            const int npx = cfg.n_leds[0] < 8 ? cfg.n_leds[0] : 8;
            for (int p = 0; p < npx; ++p) {
                // R,G,B (the buffer is G,R,B)
                std::fprintf(out, "%s[%d,%d,%d]", p ? "," : "", buf->grb[3 * p + 1], buf->grb[3 * p],
                             buf->grb[3 * p + 2]);
            }
            std::fputs("]}\n", out);
        }
    }
    if (out != stdout) std::fclose(out);
    std::free(buf);
    return 0;
}
