// c3_ui.h — C3 menu system for the 240x240 round CrowPanel (LVGL 9.1).
// Behaviour follows "Display software.xlsx". No hardware access in here:
// the sketch feeds inputs and vehicle status in, and reads the request out.

#pragma once
#include <stdint.h>
#include <C3LinkMessages.h>

enum C3Input : uint8_t {
  C3_IN_SPIN,         // knob turned; amount = signed detents
  C3_IN_PRESS,        // knob pressed
  C3_IN_TAP,          // screen single tap
  C3_IN_DOUBLE_TAP,   // screen double tap  (= up one level)
  C3_IN_SWIPE_LEFT,
  C3_IN_SWIPE_RIGHT,
};

struct C3UiHooks {
  // Ask the controller to press a cluster DIC button (hold = ~2 s press).
  void (*sendDic)(c3link::DicButton button, bool hold);
  // Ask the controller to wink the headlight doors once.
  void (*sendWink)();
};

// request: the DisplayState the sketch sends to the Teensy. The UI edits it.
void c3ui_init(c3link::DisplayState *request, const C3UiHooks &hooks);

void c3ui_input(C3Input in, int32_t amount = 0);

// Call on every new VehicleStatus, and with status = nullptr / linkUp = false
// when the link drops.
void c3ui_set_status(const c3link::VehicleStatus *status, bool linkUp);

// Call from loop(); handles short-lived feedback text.
void c3ui_tick(uint32_t nowMs);

// True once after the UI changed the request (send it + save it).
bool c3ui_take_request_changed();

// For logging / tests.
const char *c3ui_location();
