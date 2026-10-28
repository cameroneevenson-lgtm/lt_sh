// The push button (hybrid build): GPIO 17, internal pull-up, active low (WLED's hw.btn type 2). A low-priority
// task polls it every 10 ms with a 50 ms debounce; a release after < 600 ms flips the standing idle_show choice
// (arbiter + NVS, both in this task); a longer press is reserved and only logged. The test endpoint POST /button
// injects the same flip through this task (counted apart from physical presses).
#pragma once

namespace lt {

class JsonW;

namespace button {

enum class Cmd { Flip, Off, On };

bool start();
// From the HTTP handler: queue a flip (or set) for the button task. Does not count as a physical press.
void inject(Cmd c);
unsigned long presses();  // physical short presses
void status_json(JsonW& j);

}  // namespace button
}  // namespace lt
