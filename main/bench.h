// The G1b device micro-benchmarks (plan "Gates", G1b row), compiled only with PRPH_SPIKE. run() is called once
// by the analysis task on core 0 before the show starts; results go to the console and to /status "bench".
#pragma once

namespace lt {

class JsonW;

namespace bench {

void run();
void status_json(JsonW& j);  // "bench": {"ran": false} until run() finished (always present)

}  // namespace bench
}  // namespace lt
