// GET /capture?s=N: N seconds of the mic's raw int16 samples (little-endian, 22.05 kHz, before any gain),
// the input of prph_strk's tools/mic_calibrate.py. The analysis task copies each block it reads into a
// stream buffer while a capture is open; the HTTP handler drains it as chunked HTTP. The 16 KB buffer exists only
// while a capture runs (begin() creates it, end() deletes it).
#pragma once

#include <cstddef>
#include <cstdint>

namespace lt {

class JsonW;

namespace capture {

constexpr int kMaxSeconds = 300;

bool init();                         // nothing to do any more (the buffer is per capture); kept for the call sites
bool begin(uint32_t n_samples);      // false if a capture is already open or the buffer cannot be allocated
void feed(const int16_t* s, size_t n);  // analysis task: copies up to the remaining count, never blocks
size_t receive(uint8_t* dst, size_t max_bytes, uint32_t timeout_ms);  // HTTP handler
bool writer_done();                  // every requested sample has been copied (or dropped)
void end();                          // HTTP handler: done or client gone
void status_json(JsonW& j);

}  // namespace capture
}  // namespace lt
