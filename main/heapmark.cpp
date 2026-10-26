#include "heapmark.h"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

namespace lt {

namespace {
HeapMark g_marks[kMaxHeapMarks];
int g_n = 0;
portMUX_TYPE g_lock = portMUX_INITIALIZER_UNLOCKED;  // the boot tasks mark from both cores
}  // namespace

void heap_mark(const char* stage) {
    constexpr uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    HeapMark m = {stage, heap_caps_get_free_size(caps), heap_caps_get_largest_free_block(caps),
                  heap_caps_get_minimum_free_size(caps)};
    portENTER_CRITICAL(&g_lock);
    if (g_n < kMaxHeapMarks) g_marks[g_n++] = m;
    portEXIT_CRITICAL(&g_lock);
    ESP_LOGI("heap", "%-12s free %6u  largest %6u  min %6u", stage, static_cast<unsigned>(m.free),
             static_cast<unsigned>(m.largest), static_cast<unsigned>(m.min_free));
}

int heap_marks(const HeapMark** out) {
    *out = g_marks;
    return g_n;
}

}  // namespace lt
