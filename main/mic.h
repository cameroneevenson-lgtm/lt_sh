// The board's PDM microphone on I2S0 through the IDF 5 PDM RX driver: 22.05 kHz, 16-bit PCM, mono.
// Pins from settings.cpp (clock GPIO 15, data GPIO 32). The analysis task is the only reader.
#pragma once

#include <cstddef>
#include <cstdint>

namespace lt {

class JsonW;

namespace mic {

constexpr uint32_t kSampleRate = 22050;

// Creates and enables the RX channel on the calling core (its interrupt lands there). false on any error;
// the show then runs on silence and /status says "error".
// Idempotent: after stop() it re-enables the existing channel.
bool start();
// Disables the RX channel (no DMA, no interrupts, no CPU) but keeps it; ok() is false until start() again.
// Call from the same task that reads. Hybrid build: on leaving IDLE_SHOW.
void stop();
bool ok();
// RMS of the latest read in dBFS (-120 when silent or stopped).
float block_dbfs();

// Blocks until n samples are read or timeout_ms passes; returns the samples read. Updates the level and
// rate statistics. Caller zero-fills a short read.
size_t read(int16_t* dst, size_t n, uint32_t timeout_ms);

// Counts a read that came back short (timeout or driver error) from the caller's side.
void note_short_read();

void status_json(JsonW& j);

}  // namespace mic
}  // namespace lt
