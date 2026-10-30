// prph_run -- the desktop runner for the parity harness: prph::Core end to end, called the way the firmware calls it.
//   prph_run INPUT [--f32] [--out FILE] [--hz 25|50] [--draw-fps N] [--variant default|live|live2] [--inertia] [--swarm]
//            [--dither] [--dither-lock] [--brightness B] [--no-wide] [--mic-curve] [--glow] [--glow-colour] [--white-soft] [--colour-hits] [--clear-hits]
//            [--spark-width W] [--beat-blend] [--sway-clock] [--colour-clock] [--bands N]
//            [--n-virtual 144] [--n-leds 288] [--mirror] [--silence-gate] [--seconds S] [--bench] [--profile]
// INPUT is mono 22.05 kHz audio: 16-bit little-endian PCM (converted x / 32768.0f), or raw float32 with --f32.
// Writes JSONL (stdout by default) in tools/esp_profile.py's format: one {"k":"a",...} line per analysis with every Features
// field and the profile's extras (flux, rise, rms_db, density, chroma_now, chord, key, events, melody_pitch, melody_notes,
// walk_note, walk_pitch, walk_steps; NaN where there is nothing to read), then draw_fps / analysis_hz {"k":"d",...} lines
// (draw k at k / draw_fps s) with the finished frame's SHA-1 (G R B wire order) and every pixel's R G B bytes as hex ("rgb").
// --variant sets the look first (live: inertia + dither + brightness 0.35; live2: + lock, coloured glow, white_soft, colour_hits, clear_hits; as esp_profile.VARIANTS); the flags change it.
// --mic-curve applies prph_mic_curve.h and MIC_GAIN, as esp_profile.py --mic-curve does. --bench prints the mean and worst
// microseconds per analysis (feed + analyse) and per draw (push + render) to stderr, and the two state sizes.
// --profile times feed and analyse stage by stage (Core::set_clock) and prints a mean/max table to stderr; the output is unchanged.
// The tool uses stdio; the core library itself never does.
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "prph/buffers.h"
#include "prph/core.h"
#include "prph_constants.h"
#include "prph_mic_curve.h"
#include "sha1.h"

namespace {

using prph::Features;

// A float as JSON the way Python's json writes it (NaN and the infinities as names).
void put_num(std::FILE* f, float v) {
    if (std::isnan(v)) {
        std::fputs("NaN", f);
    } else if (std::isinf(v)) {
        std::fputs(v > 0 ? "Infinity" : "-Infinity", f);
    } else {
        std::fprintf(f, "%.9g", static_cast<double>(v));
    }
}

void put_arr(std::FILE* f, const char* name, const float* v, int n) {
    std::fprintf(f, ",\"%s\":[", name);
    for (int i = 0; i < n; ++i) {
        if (i) std::fputc(',', f);
        put_num(f, v[i]);
    }
    std::fputc(']', f);
}

void put_rows(std::FILE* f, const char* name, const float* v, int rows, int cols) {
    std::fprintf(f, ",\"%s\":[", name);
    for (int r = 0; r < rows; ++r) {
        std::fputs(r ? ",[" : "[", f);
        for (int c = 0; c < cols; ++c) {
            if (c) std::fputc(',', f);
            put_num(f, v[r * cols + c]);
        }
        std::fputc(']', f);
    }
    std::fputc(']', f);
}

void put_f(std::FILE* f, const char* name, float v) {
    std::fprintf(f, ",\"%s\":", name);
    put_num(f, v);
}
void put_b(std::FILE* f, const char* name, bool v) { std::fprintf(f, ",\"%s\":%s", name, v ? "true" : "false"); }
void put_i(std::FILE* f, const char* name, int v) { std::fprintf(f, ",\"%s\":%d", name, v); }

// harmony.Chord.name and Key.name
void chord_name(const prph::HarmonyChord& c, char* out, size_t n) {
    static const char* const kSuffix[3] = {"", "m", "7"};
    if (c.root < 0 || c.quality < 0 || c.quality > 2) {
        std::snprintf(out, n, "-");
    } else {
        std::snprintf(out, n, "%s%s", prph::harmony::NOTE_NAMES[c.root], kSuffix[c.quality]);
    }
}

void key_name(const prph::HarmonyKey& k, char* out, size_t n) {
    std::snprintf(out, n, "%s %s", prph::harmony::NOTE_NAMES[k.tonic], prph::harmony::MODE_WARMTH_keys[k.mode]);
}

const char* event_name(prph::ClockEvent e) {
    switch (e) {
        case prph::ClockEvent::kStart: return "start";
        case prph::ClockEvent::kUp: return "up";
        case prph::ClockEvent::kDown: return "down";
        case prph::ClockEvent::kSlip: return "slip";
    }
    return "?";
}

void write_analysis(std::FILE* f, long index, const Features& x, const prph::Probe& p) {
    std::fprintf(f, "{\"k\":\"a\",\"i\":%ld", index);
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
    put_i(f, "change_count", x.change_count);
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
    put_f(f, "wide", x.wide);
    put_rows(f, "wide_at", &x.wide_at[0][0], x.n_wide_at, 2);
    put_b(f, "swarm", x.swarm);
    // the extras (esp_profile.EXTRAS)
    put_f(f, "flux", p.flux);
    put_f(f, "rise", p.rise);
    put_f(f, "rms_db", p.rms_db);
    put_f(f, "density", p.density);
    put_arr(f, "chroma_now", p.chroma_now, 12);
    char name[32];
    chord_name(p.harmony.chord, name, sizeof name);
    std::fprintf(f, ",\"chord\":\"%s\"", name);
    key_name(p.harmony.key, name, sizeof name);
    std::fprintf(f, ",\"key\":\"%s\"", name);
    std::fputs(",\"events\":[", f);
    for (int i = 0; i < p.n_events; ++i) std::fprintf(f, "%s\"%s\"", i ? "," : "", event_name(p.events[i]));
    std::fputc(']', f);
    put_f(f, "melody_pitch", p.melody_pitch);
    put_i(f, "melody_notes", p.melody_notes);
    put_f(f, "walk_note", p.walk_note);
    put_f(f, "walk_pitch", p.walk_pitch);
    put_i(f, "walk_steps", p.walk_steps);
    std::fputs("}\n", f);
}

void write_draw(std::FILE* f, long k, const uint8_t* grb, int n_leds) {
    prph::Sha1 sha;
    sha.update(grb, static_cast<size_t>(n_leds) * 3u);
    char hex[41];
    sha.hex_digest(hex);
    std::fprintf(f, "{\"k\":\"d\",\"i\":%ld,\"sha1\":\"%s\",\"rgb\":\"", k, hex);
    static const char kHex[] = "0123456789abcdef";
    std::vector<char> line(static_cast<size_t>(n_leds) * 6u);
    for (int p = 0; p < n_leds; ++p) {  // R, G, B (the buffer is G, R, B)
        const uint8_t rgb[3] = {grb[3 * p + 1], grb[3 * p], grb[3 * p + 2]};
        for (int c = 0; c < 3; ++c) {
            line[static_cast<size_t>(6 * p + 2 * c)] = kHex[rgb[c] >> 4];
            line[static_cast<size_t>(6 * p + 2 * c + 1)] = kHex[rgb[c] & 15];
        }
    }
    std::fwrite(line.data(), 1, line.size(), f);
    std::fputs("\"}\n", f);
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

int usage() {
    std::fprintf(stderr,
                 "usage: prph_run INPUT [--f32] [--out FILE] [--hz 25|50] [--draw-fps N] [--variant default|live|live2] "
                 "[--inertia] [--swarm] [--dither] [--dither-lock] [--brightness B] [--no-wide] [--mic-curve] [--glow] [--glow-colour] [--white-soft] [--colour-hits] [--clear-hits] [--spark-width W] [--beat-blend] [--sway-clock] [--colour-clock] "
                 "[--bands N] [--n-virtual N] [--n-leds N] [--mirror] [--silence-gate] [--seconds S] [--bench] [--profile]\n");
    return 2;
}

struct Clock {
    double total = 0.0, worst = 0.0;
    long n = 0;
    void add(double us) {
        total += us;
        worst = us > worst ? us : worst;
        ++n;
    }
    double mean() const { return n ? total / static_cast<double>(n) : 0.0; }
};

double us_since(std::chrono::steady_clock::time_point t0) {
    return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
}

int64_t host_now_us() {
    return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// --profile: Core's per-stage numbers (microseconds) as a mean/max table on stderr
void print_profile(const prph::Core& core) {
    std::fprintf(stderr, "prph_run: per-stage timing, microseconds\n  %-15s %9s %9s %9s %9s\n", "stage", "mean", "max", "last",
                 "count");
    for (int s = 0; s < prph::kStageCount; ++s) {
        const prph::StageTime& st = core.profile().stage[s];
        if (st.count == 0) continue;
        std::fprintf(stderr, "  %-15s %9.1f %9lld %9lld %9lld\n", prph::Core::stage_name(s), st.mean(),
                     static_cast<long long>(st.max), static_cast<long long>(st.last), static_cast<long long>(st.count));
    }
}

prph::Core g_core;  // ~100 KB: static, as on the device

}  // namespace

int main(int argc, char** argv) {
    const char* input = nullptr;
    const char* out_path = nullptr;
    bool f32 = false;
    bool bench = false;
    bool profile = false;
    double seconds = -1.0;
    prph::Config cfg;
    // the profile's strip: 288 pixels on one output, 144 rendered and stretched, mirror off
    cfg.n_leds[0] = 288;
    cfg.n_leds[1] = 0;
    cfg.mirror = false;
    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        const bool more = i + 1 < argc;
        if (std::strcmp(a, "--f32") == 0) {
            f32 = true;
        } else if (std::strcmp(a, "--out") == 0 && more) {
            out_path = argv[++i];
        } else if (std::strcmp(a, "--hz") == 0 && more) {
            cfg.analysis_hz = std::atoi(argv[++i]);
        } else if (std::strcmp(a, "--draw-fps") == 0 && more) {
            cfg.draw_fps = std::atoi(argv[++i]);
        } else if (std::strcmp(a, "--variant") == 0 && more) {
            const char* v = argv[++i];
            if (std::strcmp(v, "live") == 0) {  // esp_profile.VARIANTS["live"]
                cfg.inertia = true;
                cfg.dither = true;
                cfg.brightness = 0.35f;
            } else if (std::strcmp(v, "live2") == 0) {  // esp_profile.VARIANTS["live2"]: live + lock, coloured glow, hits
                cfg.inertia = true;
                cfg.dither = true;
                cfg.dither_lock = true;
                cfg.brightness = 0.35f;
                cfg.melody_glow = true;
                cfg.melody_glow_colour = true;
                cfg.white_soft = true;
                cfg.colour_hits = true;
                cfg.clear_hits = true;
            } else if (std::strcmp(v, "default") != 0) {
                return usage();
            }
        } else if (std::strcmp(a, "--inertia") == 0) {
            cfg.inertia = true;
        } else if (std::strcmp(a, "--swarm") == 0) {
            cfg.swarm = true;
        } else if (std::strcmp(a, "--dither") == 0) {
            cfg.dither = true;
        } else if (std::strcmp(a, "--dither-lock") == 0) {
            cfg.dither_lock = true;
        } else if (std::strcmp(a, "--brightness") == 0 && more) {
            cfg.brightness = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(a, "--no-wide") == 0) {
            cfg.wide_hits = false;
        } else if (std::strcmp(a, "--mic-curve") == 0) {
            cfg.mic_curve = true;
            cfg.gain = prph::MIC_GAIN;
        } else if (std::strcmp(a, "--glow") == 0) {
            cfg.melody_glow = true;
        } else if (std::strcmp(a, "--glow-colour") == 0) {
            cfg.melody_glow = true;
            cfg.melody_glow_colour = true;
        } else if (std::strcmp(a, "--white-soft") == 0) {
            cfg.white_soft = true;
        } else if (std::strcmp(a, "--colour-hits") == 0) {
            cfg.colour_hits = true;
        } else if (std::strcmp(a, "--clear-hits") == 0) {
            cfg.clear_hits = true;
        } else if (std::strcmp(a, "--spark-width") == 0 && more) {
            cfg.spark_width = static_cast<float>(std::atof(argv[++i]));
        } else if (std::strcmp(a, "--beat-blend") == 0) {
            cfg.beat_blend = true;
        } else if (std::strcmp(a, "--sway-clock") == 0) {
            cfg.sway_clock = true;
        } else if (std::strcmp(a, "--colour-clock") == 0) {
            cfg.colour_clock = true;
        } else if (std::strcmp(a, "--bands") == 0 && more) {
            cfg.timbre_bands = std::atoi(argv[++i]);
        } else if (std::strcmp(a, "--n-virtual") == 0 && more) {
            cfg.n_virtual = std::atoi(argv[++i]);
        } else if (std::strcmp(a, "--n-leds") == 0 && more) {
            cfg.n_leds[0] = std::atoi(argv[++i]);
        } else if (std::strcmp(a, "--mirror") == 0) {
            cfg.mirror = true;
        } else if (std::strcmp(a, "--silence-gate") == 0) {
            cfg.silence_gate = true;
        } else if (std::strcmp(a, "--seconds") == 0 && more) {
            seconds = std::atof(argv[++i]);
        } else if (std::strcmp(a, "--bench") == 0) {
            bench = true;
        } else if (std::strcmp(a, "--profile") == 0) {
            profile = true;
        } else if (a[0] != '-' && input == nullptr) {
            input = a;
        } else {
            return usage();
        }
    }
    if (input == nullptr) return usage();
    // the profile's virtual pixels: min(pixels, virtual)
    if (cfg.n_virtual > cfg.n_leds[0]) cfg.n_virtual = cfg.n_leds[0];

    std::vector<float> samples;
    if (!read_samples(input, f32, samples)) {
        std::fprintf(stderr, "prph_run: cannot read %s\n", input);
        return 1;
    }
    if (seconds >= 0.0) {
        const size_t keep = static_cast<size_t>(seconds * static_cast<double>(cfg.sample_rate));
        if (keep < samples.size()) samples.resize(keep);
    }

    prph::Buffers* buf = static_cast<prph::Buffers*>(std::calloc(1, sizeof(prph::Buffers)));
    prph::Core& core = g_core;
    if (buf == nullptr || !core.init(cfg, *buf)) {
        std::fprintf(stderr, "prph_run: Core::init refused the settings (--hz must divide 22050 and --draw-fps)\n");
        std::free(buf);
        return 2;
    }
    std::FILE* out = stdout;
    if (out_path != nullptr) {
        out = std::fopen(out_path, "wb");
        if (out == nullptr) {
            std::fprintf(stderr, "prph_run: cannot write %s\n", out_path);
            std::free(buf);
            return 1;
        }
    }

    if (profile) core.set_clock(host_now_us);
    const size_t hop = static_cast<size_t>(core.hop());
    const int per = core.draws_per_analysis();
    std::vector<uint8_t> grb(static_cast<size_t>(core.n_leds()) * 3u);
    Features f;
    Clock analysis, draw;
    long index = 0;
    for (size_t pos = 0; pos + hop <= samples.size(); pos += hop, ++index) {
        auto t0 = std::chrono::steady_clock::now();
        core.feed(samples.data() + pos, hop);
        core.analyse(f);
        analysis.add(us_since(t0));
        write_analysis(out, index, f, core.probe());
        for (int i = 0; i < per; ++i) {
            const long k = index * per + i;
            t0 = std::chrono::steady_clock::now();
            if (i == 0) core.push(f);
            core.render(core.draw_time(k), grb.data());
            draw.add(us_since(t0));
            write_draw(out, k, grb.data(), core.n_leds());
        }
    }
    if (out != stdout) std::fclose(out);
    if (profile) {
        print_profile(core);
        std::fprintf(stderr, "  sizeof(Core) %zu B, sizeof(Buffers) %zu B\n", sizeof(prph::Core), sizeof(prph::Buffers));
    }
    if (bench) {
        std::fprintf(stderr,
                     "prph_run: %ld analyses %.1f us mean %.1f us worst; %ld draws %.1f us mean %.1f us worst; "
                     "sizeof(Core) %zu B, sizeof(Buffers) %zu B\n",
                     analysis.n, analysis.mean(), analysis.worst, draw.n, draw.mean(), draw.worst, sizeof(prph::Core),
                     sizeof(prph::Buffers));
    }
    std::free(buf);
    return 0;
}
