// The /status JSON (also printed on the console once a minute by app_main).
#pragma once

#include <cstddef>

namespace lt::status {

// Streams the JSON through one static 1 KB staging buffer into sink(ctx, data, n), in pieces; false from the sink stops it.
// Returns false if the sink refused. Safe from two tasks (a mutex guards the buffer).
bool stream(bool (*sink)(void* ctx, const char* data, size_t n), void* ctx);
// The /status JSON as one console line: "status {...}".
void log_line();
// Run-time stats builds: calls visit(ctx, handle, name, core) for every task, from the static snapshot array (no heap).
// core is 0, 1 or -1 (unpinned). Under the stage mutex.
void visit_tasks(void (*visit)(void* ctx, void* handle, const char* name, int core), void* ctx);

}  // namespace lt::status
