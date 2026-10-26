// Internal-heap readings at named boot stages, for the Budgets table (free and largest block after each).
#pragma once

#include <cstddef>

namespace lt {

struct HeapMark {
    const char* stage;
    size_t free;
    size_t largest;
    size_t min_free;
};

constexpr int kMaxHeapMarks = 10;

// Records heap_caps_get_free_size / largest_free_block (MALLOC_CAP_INTERNAL) now, and logs it.
void heap_mark(const char* stage);
int heap_marks(const HeapMark** out);

}  // namespace lt
