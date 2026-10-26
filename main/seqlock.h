// Single-writer seqlock over a double buffer: the analysis task publishes, the draw task copies. The writer
// fills the slot the reader is not using and then bumps the sequence; the reader retries if the sequence
// moved during its copy. Nothing blocks either side. T must be trivially copyable.
#pragma once

#include <atomic>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace lt {

template <class T>
class SeqLock {
    static_assert(std::is_trivially_copyable_v<T>, "SeqLock<T> copies T with memcpy");

public:
    void publish(const T& v) {
        const uint32_t s = seq_.load(std::memory_order_relaxed);
        std::memcpy(&slot_[(s + 1) & 1u], &v, sizeof(T));
        seq_.store(s + 1, std::memory_order_release);
    }

    // Copies the latest value into out; returns its sequence number (0 = nothing published yet).
    uint32_t read(T& out) const {
        for (;;) {
            const uint32_t s = seq_.load(std::memory_order_acquire);
            std::memcpy(&out, &slot_[s & 1u], sizeof(T));
            std::atomic_thread_fence(std::memory_order_acquire);
            if (seq_.load(std::memory_order_relaxed) == s) return s;
            retries_.fetch_add(1, std::memory_order_relaxed);
        }
    }

    uint32_t seq() const { return seq_.load(std::memory_order_acquire); }
    uint32_t retries() const { return retries_.load(std::memory_order_relaxed); }

private:
    T slot_[2] = {};
    std::atomic<uint32_t> seq_{0};
    mutable std::atomic<uint32_t> retries_{0};
};

}  // namespace lt
