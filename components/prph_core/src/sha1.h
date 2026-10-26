// Minimal SHA-1 for prph_run's frame hashes (parity with Python hashlib.sha1). Not used on the device.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace prph {

class Sha1 {
public:
    Sha1() { reset(); }

    void reset() {
        h_[0] = 0x67452301u;
        h_[1] = 0xEFCDAB89u;
        h_[2] = 0x98BADCFEu;
        h_[3] = 0x10325476u;
        h_[4] = 0xC3D2E1F0u;
        len_ = 0;
        fill_ = 0;
    }

    void update(const uint8_t* data, size_t n) {
        len_ += n;
        for (size_t i = 0; i < n; ++i) {
            block_[fill_++] = data[i];
            if (fill_ == 64) {
                process();
                fill_ = 0;
            }
        }
    }

    // 40 hex chars + NUL into out[41].
    void hex_digest(char* out) {
        const uint64_t bits = static_cast<uint64_t>(len_) * 8u;
        const uint8_t pad = 0x80;
        update(&pad, 1);
        const uint8_t zero = 0;
        while (fill_ != 56) update(&zero, 1);
        uint8_t lenbytes[8];
        for (int i = 0; i < 8; ++i) lenbytes[i] = static_cast<uint8_t>(bits >> (56 - 8 * i));
        update(lenbytes, 8);
        for (int i = 0; i < 5; ++i) std::snprintf(out + 8 * i, 9, "%08x", static_cast<unsigned>(h_[i]));
    }

private:
    static uint32_t rol(uint32_t v, int s) { return (v << s) | (v >> (32 - s)); }

    void process() {
        uint32_t w[80];
        for (int i = 0; i < 16; ++i) {
            w[i] = (static_cast<uint32_t>(block_[4 * i]) << 24) | (static_cast<uint32_t>(block_[4 * i + 1]) << 16) |
                   (static_cast<uint32_t>(block_[4 * i + 2]) << 8) | static_cast<uint32_t>(block_[4 * i + 3]);
        }
        for (int i = 16; i < 80; ++i) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        uint32_t a = h_[0], b = h_[1], c = h_[2], d = h_[3], e = h_[4];
        for (int i = 0; i < 80; ++i) {
            uint32_t f, k;
            if (i < 20) {
                f = (b & c) | (~b & d);
                k = 0x5A827999u;
            } else if (i < 40) {
                f = b ^ c ^ d;
                k = 0x6ED9EBA1u;
            } else if (i < 60) {
                f = (b & c) | (b & d) | (c & d);
                k = 0x8F1BBCDCu;
            } else {
                f = b ^ c ^ d;
                k = 0xCA62C1D6u;
            }
            const uint32_t t = rol(a, 5) + f + e + k + w[i];
            e = d;
            d = c;
            c = rol(b, 30);
            b = a;
            a = t;
        }
        h_[0] += a;
        h_[1] += b;
        h_[2] += c;
        h_[3] += d;
        h_[4] += e;
    }

    uint32_t h_[5];
    uint8_t block_[64];
    size_t len_;
    size_t fill_;
};

}  // namespace prph
