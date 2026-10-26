# lt_sh

Standalone ESP-IDF firmware that runs the prph_strk music light show on a WLED-class ESP32 LED
controller (Gledopto GL-C-618WL reference unit) with its own PDM microphone: no PC, no WLED.

- The show itself is `prph_core` (portable C++17), which lives in `prph_strk/prph_core` next to the
  Python reference it is checked against frame for frame, and is vendored in here by script.
- Plan, budgets, gates and the trial/revert procedure: `prph_strk/docs/ESP32_PORT_PLAN.md`.
- Branch `wled-reference` (and this branch's history before the first lt_sh commit): upstream WLED
  `main` at 20e7a71 plus all tags, reference only.

Toolchain: ESP-IDF v5.5.6, built locally (no CI).
