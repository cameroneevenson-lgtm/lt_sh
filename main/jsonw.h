// A tiny append-only JSON writer into a caller buffer (no allocation). Truncates safely when full;
// ok() tells whether everything fitted. Keys and strings are written as given (callers pass plain ASCII).
// With a sink the buffer is only a staging area: when the next token would not fit, the bytes so far go to the sink and
// the buffer starts over, so the document can be far larger than the buffer (call flush() at the end).
#pragma once

#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace lt {

class JsonW {
public:
    using Sink = bool (*)(void* ctx, const char* data, size_t n);  // false = the receiver is gone: stop writing

    JsonW(char* buf, size_t cap) : b_(buf), cap_(cap) {
        if (cap_) b_[0] = '\0';
    }
    JsonW(char* buf, size_t cap, Sink sink, void* ctx) : JsonW(buf, cap) {
        sink_ = sink;
        ctx_ = ctx;
    }

    void obj(const char* key = nullptr) { open(key, '{'); }
    void arr(const char* key = nullptr) { open(key, '['); }
    void end_obj() { close('}'); }
    void end_arr() { close(']'); }
    void null(const char* key) {
        sep(key);
        raw("null");
    }

    void kv(const char* key, const char* s) {
        sep(key);
        raw("\"%s\"", s ? s : "");
    }
    void kv(const char* key, bool v) {
        sep(key);
        raw("%s", v ? "true" : "false");
    }
    void kv(const char* key, int v) {
        sep(key);
        raw("%d", v);
    }
    void kv(const char* key, unsigned v) {
        sep(key);
        raw("%u", v);
    }
    void kv(const char* key, long v) {
        sep(key);
        raw("%ld", v);
    }
    void kv(const char* key, unsigned long v) {
        sep(key);
        raw("%lu", v);
    }
    void kv(const char* key, long long v) {
        sep(key);
        raw("%lld", v);
    }
    void kv(const char* key, unsigned long long v) {
        sep(key);
        raw("%llu", v);
    }
    // Floats with a fixed number of decimals; non-finite values become null.
    void kvf(const char* key, float v, int decimals = 3) {
        sep(key);
        if (v != v || v > 3.0e38f || v < -3.0e38f) {
            raw("null");
        } else {
            raw("%.*f", decimals, static_cast<double>(v));
        }
    }
    void kvx(const char* key, uint32_t v) {  // hex string "0x..."
        sep(key);
        raw("\"0x%08lx\"", static_cast<unsigned long>(v));
    }

    bool ok() const { return !overflow_; }
    size_t size() const { return flushed_ + len_; }  // total bytes written, flushed or not
    const char* c_str() const { return b_; }
    // Sends what is staged to the sink (a sink writer calls this once at the end).
    bool flush() {
        if (sink_ == nullptr || len_ == 0) return !overflow_;
        const bool sent = sink_(ctx_, b_, len_);
        flushed_ += len_;
        len_ = 0;
        b_[0] = '\0';
        if (!sent) overflow_ = true;
        return sent;
    }

private:
    void open(const char* key, char c) {
        sep(key);
        raw("%c", c);
        if (depth_ < kMaxDepth) first_[++depth_] = true;
    }
    void close(char c) {
        if (depth_ > 0) --depth_;
        raw("%c", c);
    }
    void sep(const char* key) {
        if (!first_[depth_]) raw(",");
        first_[depth_] = false;
        if (key) raw("\"%s\":", key);
    }
    void raw(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
        if (overflow_) return;
        for (int attempt = 0; attempt < 2; ++attempt) {
            if (len_ + 1 >= cap_) {
                if (attempt == 0 && sink_ != nullptr && len_ != 0 && flush()) continue;
                overflow_ = true;
                return;
            }
            va_list ap;
            va_start(ap, fmt);
            const int n = vsnprintf(b_ + len_, cap_ - len_, fmt, ap);
            va_end(ap);
            if (n >= 0 && len_ + static_cast<size_t>(n) < cap_) {
                len_ += static_cast<size_t>(n);
                return;
            }
            b_[len_] = '\0';  // did not fit: with a sink, send what was staged and format again into the empty buffer
            if (attempt == 0 && sink_ != nullptr && len_ != 0 && flush()) continue;
            overflow_ = true;
            return;
        }
    }

    static constexpr int kMaxDepth = 12;
    char* b_;
    size_t cap_;
    size_t len_ = 0;
    size_t flushed_ = 0;
    Sink sink_ = nullptr;
    void* ctx_ = nullptr;
    int depth_ = 0;
    bool first_[kMaxDepth + 1] = {true};
    bool overflow_ = false;
};

}  // namespace lt
