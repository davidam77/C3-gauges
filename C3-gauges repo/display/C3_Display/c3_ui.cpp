// c3_ui.cpp — menu system, see c3_ui.h and "Display software.xlsx".
//
// Structure
//   Top menu  : one full page per item. Knob spin scrolls, knob press opens.
//               Items: Ignition (boot / maker mark), Climate, DIC,
//               Headlights (headlight switch on), Wipers (wiper switch on),
//               Exhaust (only when the controller reports it installed).
//   Sub-menus : inputs per the spreadsheet; screen double tap = up one level.
//
// Everything is drawn with a fixed set of widgets; render() just changes
// their text / colour / visibility from the current state.

#include "c3_ui.h"
#include <lvgl.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

using namespace c3link;

namespace {

// ---------------------------------------------------------------- look
const uint32_t COL_BG      = 0x000000;
const uint32_t COL_TEXT    = 0xFFFFFF;
const uint32_t COL_DIM     = 0x8A9099;
const uint32_t COL_ACCENT  = 0x2F9BFF;   // blue, as in the Elecrow demo
const uint32_t COL_ARC_BG  = 0x262A30;
const uint32_t COL_KEY_OK  = 0x0B7A2C;   // ignition screen, phone key present
const uint32_t COL_KEY_NO  = 0x9C1212;   // ignition screen, no phone key
const uint32_t COL_ALERT   = 0xFF453A;
const uint32_t COL_AMBER   = 0xFFB020;

const int SETPOINT_MIN_F10 = 600;
const int SETPOINT_MAX_F10 = 850;
const int BLOWER_MAX = 4;
const int WIPER_DELAY_MIN = 1, WIPER_DELAY_MAX = 10;
const uint32_t FEEDBACK_MS = 1200;

enum Page : uint8_t { PG_IGNITION, PG_CLIMATE, PG_DIC, PG_HEADLIGHTS, PG_WIPERS, PG_EXHAUST, PG_COUNT };
const char *const PAGE_TITLE[PG_COUNT] = {"IGNITION", "CLIMATE", "DIC", "HEADLIGHTS", "WIPERS", "EXHAUST"};

// DIC menu items in display order -> cluster buttons
const char *const DIC_NAME[] = {"GAS", "GAUGE", "TRIP", "OPTION"};
const DicButton   DIC_BTN[]  = {DIC_FUEL, DIC_GAUGES, DIC_TRIP, DIC_OPTION};
const int DIC_ITEMS = 4;
const int DIC_DEFAULT = 2;   // TRIP

// Headlight menu: the four modes, then WINK (an action, not a mode)
const char *const HL_NAME[] = {"LOW", "HIGH", "RUNNING", "DOORS UP", "WINK"};
const char *const HL_DESC[] = {"doors up, low beam", "doors up, high beam", "running lights only",
                               "doors up, lamps off", "blink the doors once"};
const int HL_ITEMS = HL_MODE_COUNT + 1;
const int HL_WINK  = HL_MODE_COUNT;

const char *const VENT_NAME[HVAC_MODE_COUNT] = {"VENT", "BI-LEVEL", "FLOOR", "FLOOR + DEF", "DEFROST"};

// ---------------------------------------------------------------- state
DisplayState *req = nullptr;
C3UiHooks hooks = {nullptr, nullptr};
VehicleStatus st;
bool stValid = false;
bool stBaseline = false;   // have a previous status to compare against (for switch/engine edges)
bool linkUp = false;
bool reqChanged = false;

Page page = PG_IGNITION;
bool inSub = false;
int dicSel = DIC_DEFAULT;
int hlSel = HL_LOW;

uint32_t nowMs = 0;
uint32_t feedbackUntil = 0;
char feedback[24] = "";

char location[32] = "";

// ---------------------------------------------------------------- widgets
lv_obj_t *scr;
lv_obj_t *arc;         // value ring (setpoint, fan, delay)
lv_obj_t *lblTitle;
lv_obj_t *lblBig;
lv_obj_t *lblLine1;
lv_obj_t *lblLine2;
lv_obj_t *lblHint;
lv_obj_t *dots[PG_COUNT];
lv_obj_t *badge;       // "NO LINK"

// ---------------------------------------------------------------- helpers
void setText(lv_obj_t *l, const char *t) {
  if (strcmp(lv_label_get_text(l), t) != 0) lv_label_set_text(l, t);
}

void show(lv_obj_t *o, bool on) {
  if (on) lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
  else    lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
}

void setColor(lv_obj_t *l, uint32_t c) { lv_obj_set_style_text_color(l, lv_color_hex(c), 0); }

// Biggest font that keeps the main value inside the round glass.
void setBig(const char *t) {
  size_t n = strlen(t);
  const lv_font_t *f = n <= 4 ? &lv_font_montserrat_48
                     : n <= 6 ? &lv_font_montserrat_40
                     : n <= 8 ? &lv_font_montserrat_32
                              : &lv_font_montserrat_24;
  lv_obj_set_style_text_font(lblBig, f, 0);
  setText(lblBig, t);
}

lv_obj_t *makeLabel(const lv_font_t *font, uint32_t color, int y) {
  lv_obj_t *l = lv_label_create(scr);
  lv_obj_set_style_text_font(l, font, 0);
  setColor(l, color);
  lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
  lv_label_set_text(l, "");
  lv_obj_align(l, LV_ALIGN_CENTER, 0, y);
  return l;
}

bool headlightSwitchOn() { return stValid && (st.switchFlags & SW_HEADLIGHT_ON); }
bool wiperSwitchOn()     { return stValid && (st.switchFlags & SW_WIPER_ON); }
bool exhaustInstalled()  { return stValid && (st.switchFlags & SW_EXHAUST_INSTALLED); }
bool phoneKey()          { return stValid && (st.powerFlags & PWR_PHONE_KEY); }

bool available(Page p) {
  switch (p) {
    case PG_HEADLIGHTS: return headlightSwitchOn();
    case PG_WIPERS:     return wiperSwitchOn();
    case PG_EXHAUST:    return exhaustInstalled();
    default:            return true;
  }
}

void markChanged() { reqChanged = true; }

// Jump straight into a menu (opened, so the knob works on it immediately).
void openMenu(Page p) {
  page = p;
  inSub = true;
  if (p == PG_HEADLIGHTS) hlSel = req->headlightMode < HL_MODE_COUNT ? (int)req->headlightMode : (int)HL_LOW;
}

void flash(const char *t) {
  snprintf(feedback, sizeof(feedback), "%s", t);
  feedbackUntil = nowMs + FEEDBACK_MS;
}

void fmtTemp(char *buf, size_t n, int16_t f10) {
  if (f10 == TEMP_INVALID) snprintf(buf, n, "--\xC2\xB0" "F");
  else snprintf(buf, n, "%d\xC2\xB0" "F", (f10 + (f10 >= 0 ? 5 : -5)) / 10);
}

const char *wiperName(uint8_t m) {
  switch (m) {
    case WIPER_HIGH:         return "FAST";
    case WIPER_LOW:          return "SLOW";
    case WIPER_INTERMITTENT: return "INT";
    default:                 return "OFF";
  }
}

void setArc(int minV, int maxV, int v, uint32_t color) {
  lv_arc_set_range(arc, minV, maxV);
  lv_arc_set_value(arc, v);
  lv_obj_set_style_arc_color(arc, lv_color_hex(color), LV_PART_INDICATOR);
  show(arc, true);
}

// Place the page-indicator dots along the bottom of the circle,
// one per available top-menu item.
void layoutDots() {
  int n = 0;
  for (int p = 0; p < PG_COUNT; p++) if (available((Page)p)) n++;
  const float spacing = 9.0f;       // degrees between dots
  // first item on the left: angles run counter-clockwise across the bottom
  float a = 90.0f + spacing * (n - 1) / 2.0f;
  for (int p = 0; p < PG_COUNT; p++) {
    if (!available((Page)p) || inSub) { show(dots[p], false); continue; }
    float rad = a * 3.14159265f / 180.0f;
    int x = (int)(120 + 106 * cosf(rad)) - 4;
    int y = (int)(120 + 106 * sinf(rad)) - 4;
    lv_obj_set_pos(dots[p], x, y);
    bool cur = (p == page);
    lv_obj_set_style_bg_color(dots[p], lv_color_hex(cur ? COL_TEXT : 0x4A4F57), 0);
    show(dots[p], true);
    a -= spacing;
  }
}

// ---------------------------------------------------------------- render
void render() {
  // If the page we're on just became unavailable: switch turned off -> Climate;
  // link lost -> ignition screen.
  if (!available(page)) {
    if (stValid) openMenu(PG_CLIMATE);
    else { page = PG_IGNITION; inSub = false; }
  }

  char b1[48], b2[48], b3[24];
  bool ignition = (page == PG_IGNITION);

  lv_obj_set_style_bg_color(scr, lv_color_hex(ignition ? (phoneKey() ? COL_KEY_OK : COL_KEY_NO) : COL_BG), 0);
  show(arc, false);
  show(lblTitle, !ignition);
  setText(lblTitle, PAGE_TITLE[page]);
  setColor(lblTitle, inSub ? COL_ACCENT : COL_DIM);
  setColor(lblBig, COL_TEXT);
  setColor(lblLine1, COL_TEXT);
  setColor(lblLine2, COL_DIM);
  setText(lblLine1, "");
  setText(lblLine2, "");
  setText(lblHint, inSub ? "double-tap: back" : (ignition ? "" : "press to open"));

  bool autoMode = req->hvacFlags & HVAC_F_AUTO;
  bool ac       = req->hvacFlags & HVAC_F_AC;

  switch (page) {
    case PG_IGNITION:
      // TODO: replace with the maker-mark image once the artwork is supplied.
      setBig("C3");
      setText(lblLine1, phoneKey() ? "KEY DETECTED" : "NO KEY");
      setColor(lblLine2, COL_TEXT);
      break;

    case PG_CLIMATE:
      if (autoMode) {
        fmtTemp(b1, sizeof b1, req->setpointF10);
        setBig(b1);
        snprintf(b2, sizeof b2, "AUTO   A/C %s", ac ? "ON" : "OFF");
        setText(lblLine1, b2);
        if (inSub) setArc(SETPOINT_MIN_F10, SETPOINT_MAX_F10, req->setpointF10, COL_ACCENT);
      } else {
        if (req->blower == 0) snprintf(b1, sizeof b1, "FAN OFF");
        else snprintf(b1, sizeof b1, "FAN %u", req->blower);
        setBig(b1);
        snprintf(b2, sizeof b2, "A/C %s   %s", ac ? "ON" : "OFF",
                 req->hvacMode < HVAC_MODE_COUNT ? VENT_NAME[req->hvacMode] : "?");
        setText(lblLine1, b2);
        if (inSub) setArc(0, BLOWER_MAX, req->blower, COL_ACCENT);
      }
      if (stValid) {
        fmtTemp(b3, sizeof b3, st.cabinF10);
        snprintf(b2, sizeof b2, "inside %s", b3);
        setText(lblLine2, b2);
      }
      break;

    case PG_DIC:
      setBig(DIC_NAME[dicSel]);
      if (inSub) {
        snprintf(b1, sizeof b1, "< %s     %s >",
                 DIC_NAME[(dicSel + DIC_ITEMS - 1) % DIC_ITEMS], DIC_NAME[(dicSel + 1) % DIC_ITEMS]);
        setText(lblLine1, b1);
        setColor(lblLine1, COL_DIM);
        setText(lblLine2, "tap: press   knob: reset");
      }
      break;

    case PG_HEADLIGHTS: {
      // What the lamps are actually doing, from the controller
      const char *beam = "lamps off";
      if (st.lampFlags & LAMP_HEADLIGHTS) beam = (st.lampFlags & LAMP_HIGH_BEAM) ? "high beam" : "low beam";
      else if (st.lampFlags & LAMP_PARK)  beam = "running lights";
      snprintf(b2, sizeof b2, "%s, %s", (st.lampFlags & LAMP_DOORS_UP) ? "doors up" : "doors down", beam);

      if (!inSub) {
        int m = req->headlightMode < HL_MODE_COUNT ? (int)req->headlightMode : (int)HL_LOW;
        setBig(HL_NAME[m]);
        setText(lblLine1, b2);          // actual state reported by the controller
      } else {
        setBig(HL_NAME[hlSel]);
        bool active = (hlSel == req->headlightMode);
        if (active) setColor(lblBig, COL_ACCENT);
        snprintf(b1, sizeof b1, "< %s     %s >",
                 HL_NAME[(hlSel + HL_ITEMS - 1) % HL_ITEMS], HL_NAME[(hlSel + 1) % HL_ITEMS]);
        setText(lblLine1, b1);
        setColor(lblLine1, COL_DIM);
        setText(lblLine2, active ? "selected" : HL_DESC[hlSel]);
        if (active) setColor(lblLine2, COL_ACCENT);
      }
      break;
    }

    case PG_WIPERS:
      setBig(wiperName(req->wiperMode));
      if (req->wiperMode == WIPER_INTERMITTENT) {
        snprintf(b1, sizeof b1, "DELAY %u", req->wiperDelay);
        setText(lblLine1, b1);
        if (inSub) setArc(WIPER_DELAY_MIN, WIPER_DELAY_MAX, req->wiperDelay, COL_ACCENT);
      }
      if (inSub) setText(lblLine2, "press: speed   spin: delay");
      break;

    case PG_EXHAUST: {
      bool open = (req->exhaustMode == EXHAUST_OPEN);
      setBig(open ? "Awesome" : "less Awesome");
      if (open) setColor(lblBig, COL_AMBER);
      setText(lblLine1, open ? "valves open" : "valves closed");
      if (inSub) setText(lblLine2, "tap to toggle");
      break;
    }

    default:
      break;
  }

  if (feedbackUntil && (int32_t)(feedbackUntil - nowMs) > 0) {
    setText(lblLine2, feedback);
    setColor(lblLine2, COL_ACCENT);
  }

  show(badge, !linkUp);
  layoutDots();
  snprintf(location, sizeof location, "%s%s", inSub ? "sub:" : "top:", PAGE_TITLE[page]);
}

// ---------------------------------------------------------------- inputs
void topInput(C3Input in, int32_t amount) {
  if (in == C3_IN_SPIN && amount != 0) {
    int dir = amount > 0 ? 1 : -1;
    int steps = amount > 0 ? amount : -amount;
    int p = page;
    while (steps--) {
      do { p = (p + dir + PG_COUNT) % PG_COUNT; } while (!available((Page)p));
    }
    page = (Page)p;
  } else if (in == C3_IN_PRESS && page != PG_IGNITION) {
    inSub = true;
    if (page == PG_HEADLIGHTS) hlSel = req->headlightMode < HL_MODE_COUNT ? (int)req->headlightMode : (int)HL_LOW;
  }
}

void climateInput(C3Input in, int32_t amount) {
  bool autoMode = req->hvacFlags & HVAC_F_AUTO;
  switch (in) {
    case C3_IN_SPIN:
      if (autoMode) {
        int v = req->setpointF10 + amount * 10;
        if (v < SETPOINT_MIN_F10) v = SETPOINT_MIN_F10;
        if (v > SETPOINT_MAX_F10) v = SETPOINT_MAX_F10;
        req->setpointF10 = (int16_t)v;
      } else {
        int v = req->blower + amount;
        if (v < 0) v = 0;
        if (v > BLOWER_MAX) v = BLOWER_MAX;
        req->blower = (uint8_t)v;
      }
      break;
    case C3_IN_SWIPE_LEFT:
    case C3_IN_SWIPE_RIGHT:
      req->hvacFlags ^= HVAC_F_AUTO;
      break;
    case C3_IN_PRESS:
      req->hvacFlags ^= HVAC_F_AC;
      break;
    case C3_IN_TAP:
      if (!autoMode) req->hvacMode = (uint8_t)((req->hvacMode + 1) % HVAC_MODE_COUNT);
      break;
    default:
      return;
  }
  req->hvacFlags |= HVAC_F_POWER;
  markChanged();
}

void dicInput(C3Input in, int32_t amount) {
  switch (in) {
    case C3_IN_SPIN:
      dicSel = ((dicSel + (int)amount) % DIC_ITEMS + DIC_ITEMS) % DIC_ITEMS;
      break;
    case C3_IN_TAP:
      if (hooks.sendDic) hooks.sendDic(DIC_BTN[dicSel], false);
      flash("pressed");
      break;
    case C3_IN_PRESS:
      if (hooks.sendDic) hooks.sendDic(DIC_RESET, true);
      flash("reset");
      break;
    default:
      break;  // swipe reserved
  }
}

void wiperInput(C3Input in, int32_t amount) {
  switch (in) {
    case C3_IN_SPIN:
      if (req->wiperMode == WIPER_INTERMITTENT) {
        int v = req->wiperDelay + amount;
        if (v < WIPER_DELAY_MIN) v = WIPER_DELAY_MIN;
        if (v > WIPER_DELAY_MAX) v = WIPER_DELAY_MAX;
        req->wiperDelay = (uint8_t)v;
        markChanged();
      }
      break;
    case C3_IN_PRESS:
    case C3_IN_SWIPE_LEFT:
    case C3_IN_SWIPE_RIGHT:
      // intermittent -> slow -> fast -> intermittent
      req->wiperMode = req->wiperMode == WIPER_INTERMITTENT ? WIPER_LOW
                     : req->wiperMode == WIPER_LOW          ? WIPER_HIGH
                                                            : WIPER_INTERMITTENT;
      markChanged();
      break;
    default:
      break;
  }
}

void headlightInput(C3Input in, int32_t amount) {
  switch (in) {
    case C3_IN_SPIN:
      hlSel = ((hlSel + (int)amount) % HL_ITEMS + HL_ITEMS) % HL_ITEMS;
      break;
    case C3_IN_SWIPE_LEFT:
      hlSel = (hlSel + 1) % HL_ITEMS;
      break;
    case C3_IN_SWIPE_RIGHT:
      hlSel = (hlSel + HL_ITEMS - 1) % HL_ITEMS;
      break;
    case C3_IN_PRESS:
    case C3_IN_TAP:
      if (hlSel == HL_WINK) {
        if (hooks.sendWink) hooks.sendWink();
        flash("wink!");
      } else if (req->headlightMode != hlSel) {
        req->headlightMode = (uint8_t)hlSel;
        markChanged();
      }
      break;
    default:
      break;
  }
}

void exhaustInput(C3Input in) {
  if (in != C3_IN_TAP) return;
  req->exhaustMode = (req->exhaustMode == EXHAUST_OPEN) ? EXHAUST_CLOSED : EXHAUST_OPEN;
  markChanged();
}

}  // namespace

// ---------------------------------------------------------------- public API

void c3ui_init(DisplayState *request, const C3UiHooks &h) {
  req = request;
  hooks = h;

  scr = lv_screen_active();
  lv_obj_set_style_bg_color(scr, lv_color_hex(COL_BG), 0);
  lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
  lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

  arc = lv_arc_create(scr);
  lv_obj_set_size(arc, 228, 228);
  lv_obj_center(arc);
  lv_arc_set_bg_angles(arc, 135, 45);           // 270° sweep, gap at the bottom
  lv_obj_remove_style(arc, nullptr, LV_PART_KNOB);
  lv_obj_remove_flag(arc, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_set_style_arc_width(arc, 6, LV_PART_MAIN);
  lv_obj_set_style_arc_width(arc, 6, LV_PART_INDICATOR);
  lv_obj_set_style_arc_color(arc, lv_color_hex(COL_ARC_BG), LV_PART_MAIN);

  lblTitle = makeLabel(&lv_font_montserrat_16, COL_DIM, -68);
  lblBig   = makeLabel(&lv_font_montserrat_48, COL_TEXT, -12);
  lblLine1 = makeLabel(&lv_font_montserrat_18, COL_TEXT, 34);
  lblLine2 = makeLabel(&lv_font_montserrat_14, COL_DIM, 58);
  lblHint  = makeLabel(&lv_font_montserrat_12, COL_DIM, 80);

  for (int p = 0; p < PG_COUNT; p++) {
    dots[p] = lv_obj_create(scr);
    lv_obj_set_size(dots[p], 8, 8);
    lv_obj_set_style_radius(dots[p], LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_width(dots[p], 0, 0);
    lv_obj_set_style_pad_all(dots[p], 0, 0);
    lv_obj_remove_flag(dots[p], LV_OBJ_FLAG_SCROLLABLE);
  }

  badge = lv_label_create(lv_layer_top());
  lv_obj_set_style_text_font(badge, &lv_font_montserrat_12, 0);
  lv_obj_set_style_text_color(badge, lv_color_hex(COL_TEXT), 0);
  lv_obj_set_style_bg_color(badge, lv_color_hex(COL_ALERT), 0);
  lv_obj_set_style_bg_opa(badge, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(badge, 8, 0);
  lv_obj_set_style_pad_hor(badge, 8, 0);
  lv_obj_set_style_pad_ver(badge, 2, 0);
  lv_label_set_text(badge, "NO LINK");
  lv_obj_align(badge, LV_ALIGN_TOP_MID, 0, 22);

  memset(&st, 0, sizeof st);
  page = PG_IGNITION;
  inSub = false;
  render();
}

void c3ui_input(C3Input in, int32_t amount) {
  if (!req) return;
  if (!inSub) {
    topInput(in, amount);
  } else if (in == C3_IN_DOUBLE_TAP) {
    inSub = false;
  } else {
    switch (page) {
      case PG_CLIMATE: climateInput(in, amount); break;
      case PG_DIC:     dicInput(in, amount);     break;
      case PG_WIPERS:  wiperInput(in, amount);   break;
      case PG_EXHAUST: exhaustInput(in);         break;
      case PG_HEADLIGHTS: headlightInput(in, amount); break;
      default: break;
    }
  }
  render();
}

void c3ui_set_status(const VehicleStatus *status, bool up) {
  linkUp = up;
  if (!(status && up)) {
    stValid = false;
    stBaseline = false;   // next status after the link returns is a fresh baseline
    if (req) render();
    return;
  }

  VehicleStatus prev = st;
  bool compare = stBaseline;
  st = *status;
  stValid = true;
  stBaseline = true;

  // Automatic jumps, on changes only (a switch already on at power-up
  // doesn't steal the screen). Later lines win if two happen at once.
  if (compare && req) {
    auto rose = [&](uint8_t was, uint8_t now, uint8_t bit) { return !(was & bit) && (now & bit); };
    if (rose(prev.powerFlags,  st.powerFlags,  PWR_ENGINE_RUN))  openMenu(PG_CLIMATE);
    if (rose(prev.switchFlags, st.switchFlags, SW_WIPER_ON))     openMenu(PG_WIPERS);
    if (rose(prev.switchFlags, st.switchFlags, SW_HEADLIGHT_ON)) openMenu(PG_HEADLIGHTS);
    // Switch turned off while its menu is showing -> Climate (handled in render()).
  }
  if (req) render();
}

void c3ui_tick(uint32_t now) {
  nowMs = now;
  if (feedbackUntil && (int32_t)(feedbackUntil - now) <= 0) {
    feedbackUntil = 0;
    if (req) render();
  }
}

bool c3ui_take_request_changed() {
  bool c = reqChanged;
  reqChanged = false;
  return c;
}

const char *c3ui_location() { return location; }
