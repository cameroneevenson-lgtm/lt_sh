// The /status JSON (also printed on the console once a minute by app_main).
#pragma once

#include <cstddef>

namespace lt::status {

// Writes the JSON into buf (NUL-terminated); returns its length. If it does not fit, buf holds {"truncated":true,...} instead.
size_t render(char* buf, size_t cap);
// The /status JSON as one console line: "status {...}".
void log_line();

}  // namespace lt::status
