// The /status JSON (also printed on the console once a minute by app_main).
#pragma once

#include <cstddef>

namespace lt::status {

// Streams the JSON through one static 1 KB staging buffer into sink(ctx, data, n), in pieces; false from the sink stops it.
// Returns false if the sink refused. Safe from two tasks (a mutex guards the buffer).
bool stream(bool (*sink)(void* ctx, const char* data, size_t n), void* ctx);
// The /status JSON as one console line: "status {...}".
void log_line();

}  // namespace lt::status
