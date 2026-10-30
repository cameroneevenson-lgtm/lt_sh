// Firmware settings: the board's wiring (compile-time, the GL-C-618WL's G0 readout) and the installation's
// settings (NVS namespace "lt_sh", defaults = the PC's [wled] defaults and this unit's wiring).
// Every pin number lives in settings.cpp; a pin typed anywhere else is a bug.
#pragma once

#include <cstddef>

#include "prph/config.h"

namespace lt {

struct Pins {
    int led[2];        // output 1 (LEDs 0..n0-1), output 2 (the next n1)
    int button;        // push button, active low with the internal pull-up (WLED's hw.btn: GPIO 17 on the reference unit)
    int relay;         // LED power relay/MOSFET, active high (WLED's hw.relay: GPIO 18 on the reference unit); -1 = none
    int mic_clk;       // PDM clock (out)
    int mic_data;      // PDM data (in)
    int eth_mdc;
    int eth_mdio;
    int eth_power;     // LAN8720 power/reset line (WLED's "eth_power"); driven by the IDF PHY reset
    int eth_phy_addr;
    int eth_clk_in;    // RMII 50 MHz clock input; fixed to GPIO 0 by the chip and sdkconfig
};

struct Settings {
    int n_leds[2];
    bool mirror;
    int n_virtual;
    float max_ma;
    float ma_per_led;
    float idle_ma_per_led;
    float gain;            // linear multiplier on the float samples
    bool melody_glow;
    bool colour_clock;
    int analysis_hz;       // 25 or 50
    bool mic_right_slot;   // PDM slot: false = left (the IDF mono default), true = right
    bool idle_show;        // hybrid: the standing choice - the on-device show runs whenever the PC is idle (NVS u8 idle_show)
    int draw_fps;          // hybrid: the on-device show's draw rate (NVS draw_fps, default 100; a multiple of analysis_hz)
    float brightness;      // the show's brightness 0..1 (NVS bright; default 0.35, the PC's [wled] brightness)
    bool silence_gate;     // prph_core's silence gate (NVS gate; default on: the device's mic hears the room)
    bool dither;           // prph_core's temporal dither (NVS dither; default on: the PC's live look)
    bool dither_lock;      // channel-locked dither (NVS dlock; default on); only matters while dither is on
    bool beat_blend;       // BeatBlend on the Kalman clock (NVS blend; default off)
    bool sway_clock;       // chord-change sway clock (NVS sway; default off)
    float spark_width;     // ticks and sparks this x their sigma, 0.2..2.0 (NVS swidth float bits; default 1.0)
    bool colour_hits;      // every flash takes the picture's colour (NVS chits; default on: the PC's live look)
    bool clear_hits;       // hits combine by max and fade faster as they come faster (NVS clhits; default on)
};

const Pins& pins();
const Settings& settings();

// Reads NVS over the defaults (missing or out-of-range keys keep the default). Call once, after nvs_flash_init.
void settings_load();
// How many keys came from NVS rather than the defaults.
int settings_from_nvs();

// Persists the standing idle_show choice (NVS u8 "idle_show") and updates settings(). Called from the button task.
bool settings_save_idle_show(bool on);
// Persists draw_fps (NVS i32 "draw_fps"), brightness (u32 bits "bright"), the silence gate (u8 "gate") and dither
// (u8 "dither"), dither_lock (u8 "dlock"), beat_blend (u8 "blend"), sway_clock (u8 "sway"), spark_width (u32 bits "swidth"),
// colour_hits (u8 "chits") and clear_hits (u8 "clhits"), each only when given (< 0 = leave it); the values must already be checked with settings_valid_*().
// Read at the next boot only: the core is configured once (POST /settings restarts the unit).
bool settings_save_show(int draw_fps, float brightness, int silence_gate, int dither, int dither_lock, int beat_blend,
                        int sway_clock, float spark_width, int colour_hits, int clear_hits);
bool settings_valid_draw_fps(int fps);
bool settings_valid_brightness(float b);
bool settings_valid_spark_width(float w);

int n_leds_total();
prph::Config core_config();

class JsonW;
void settings_json(JsonW& j);

}  // namespace lt
