// Teensy_DisplayLink.ino — Teensy 4.1 side of the CrowPanel display link.
//
// Bench test sketch: talks to the display over Serial2 using the C3Link
// library, sends simulated vehicle status, applies the driver's requests
// (or the fallback defaults when the link is lost), and drives the DIC
// button emulator optos. Real sensor reads / relay outputs drop in at the
// TODO marks.
//
// Wiring (Sheet1 "Display Link" rows):
//   Teensy pin 8 (Serial2 TX) -> CrowPanel UART port RX (GPIO44)
//   Teensy pin 7 (Serial2 RX) <- CrowPanel UART port TX (GPIO43)
//   GND <-> GND. 3.3 V logic both ends, no level shifting.
//
// USB serial console (115200) for bench testing:
//   h = headlight switch on/off (lamps follow the mode picked on the display)
//   w = wiper switch on/off        k = phone key present/absent
//   x = exhaust installed yes/no   r = RUN on/off
//   s = link statistics            ? = help

#include <C3Link.h>
using namespace c3link;

#define DISPLAY_PORT Serial2

// Set to 0 until the I/O carrier is built, so the DIC pins are left alone.
#define ENABLE_DIC_OUTPUTS 1

// DIC button emulator opto drive pins (Sheet1: pins 38, 39, 40, 41, 20),
// in DicButton order: GAUGES, TRIP, OPTION, RESET, FUEL.
static const uint8_t DIC_PINS[DIC_BUTTON_COUNT] = {38, 39, 40, 41, 20};
static const uint32_t DIC_TAP_MS  = 150;
static const uint32_t DIC_HOLD_MS = 2000;

// Extra UART buffer so a burst from the display never overflows while the
// main loop is busy elsewhere (CAN, Class 2, 1-Wire conversions...).
static uint8_t serial2RxBuf[256];
static uint8_t serial2TxBuf[256];

Link link;

// --- State ---------------------------------------------------------------
static DisplayState request;           // last request received from the display
static bool         requestValid = false;
static bool         wasConnected = false;
static bool         fallbackSeen = false;

// Bench-test stand-ins for real inputs
static bool    simHeadlightSw = false;
static bool    simWiperSw  = false;
static bool    simPhoneKey = false;
static bool    simRun      = true;
static bool    exhaustInstalled = false;   // set true once the Valvetronic kit is fitted

static WiperMode lastActiveWiper = WIPER_OFF;

// Non-blocking DIC "button press"
static int8_t   dicActivePin = -1;
static uint32_t dicReleaseAt = 0;

// --- Forward declarations ------------------------------------------------
void onDisplayFrame(uint8_t type, const uint8_t *payload, uint8_t len, void *ctx);
DisplayState effectiveRequest();
DisplayState fallbackRequest();
void sendVehicleStatus(const DisplayState &eff);
void startDicPress(uint8_t button, bool longPress);
void serviceDic();
void handleConsole();
void printRequest(const char *tag, const DisplayState &r);

// -------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  DISPLAY_PORT.begin(DEFAULT_BAUD);
  DISPLAY_PORT.addMemoryForRead(serial2RxBuf, sizeof(serial2RxBuf));
  DISPLAY_PORT.addMemoryForWrite(serial2TxBuf, sizeof(serial2TxBuf));

#if ENABLE_DIC_OUTPUTS
  for (uint8_t p : DIC_PINS) {
    pinMode(p, OUTPUT);
    digitalWrite(p, LOW);
  }
#endif

  link.begin(DISPLAY_PORT, onDisplayFrame);

  delay(200);
  Serial.println("[C3] Teensy display link ready. '?' for help.");
}

void loop() {
  link.poll();
  serviceDic();
  handleConsole();

  // Link up/down transitions
  bool up = link.connected() && requestValid;
  if (up != wasConnected) {
    wasConnected = up;
    if (up) {
      Serial.println("[C3] Display link UP");
    } else {
      fallbackSeen = true;
      Serial.println("[C3] Display link LOST -> fallback: climate AUTO 72F, wipers default");
    }
  }

  static uint32_t lastStatus = 0;
  if (millis() - lastStatus >= STATE_PERIOD_MS) {
    lastStatus = millis();
    DisplayState eff = effectiveRequest();

    // TODO: apply eff to the real outputs here:
    //   HVAC  -> blower relays OUT5..OUT8, blend/recirc/mode actuators (I2C 0x60)
    //   Wiper -> OUT1/OUT2 relays, intermittent timer from eff.wiperDelay
    //   Exhaust -> OUT4 (merge with the physical Quiet/Auto/Loud toggle DI3/DI4)
    lastActiveWiper = (WiperMode)eff.wiperMode;

    sendVehicleStatus(eff);
  }
}

// -------------------------------------------------------------------------
// Receive from display
// -------------------------------------------------------------------------

void onDisplayFrame(uint8_t type, const uint8_t *payload, uint8_t len, void *ctx) {
  (void)ctx;
  switch (type) {
    case MSG_DISPLAY_STATE: {
      if (len != sizeof(DisplayState)) return;
      DisplayState r;
      memcpy(&r, payload, sizeof r);
      if (r.protoVersion != PROTOCOL_VERSION) {
        static uint32_t lastWarn = 0;
        if (millis() - lastWarn > 5000) {
          lastWarn = millis();
          Serial.printf("[C3] Protocol mismatch: display v%u, Teensy v%u — ignoring requests\n",
                        r.protoVersion, PROTOCOL_VERSION);
        }
        requestValid = false;
        return;
      }
      if (!requestValid || memcmp(&r, &request, sizeof r) != 0) printRequest("REQ", r);
      request = r;
      requestValid = true;
      break;
    }

    case MSG_HEADLIGHT_WINK:
      Serial.println("[C3] headlight WINK");
      // TODO: when the controller drives the door module, cycle the doors once here.
      break;

    case MSG_DIC_BUTTON: {
      if (len != sizeof(DicPress)) return;
      DicPress d;
      memcpy(&d, payload, sizeof d);
      if (d.button >= DIC_BUTTON_COUNT) return;
      Serial.printf("[C3] DIC button %u %s\n", d.button, d.longPress ? "HOLD" : "tap");
      startDicPress(d.button, d.longPress);
      break;
    }

    default:
      break;  // unknown types are ignored so newer displays don't break older controllers
  }
}

// What the controller should actually do right now: the display's request
// while the link is healthy, otherwise the safe defaults.
DisplayState effectiveRequest() {
  DisplayState e = (link.connected() && requestValid) ? request : fallbackRequest();
  // The wiper rocker is the master on/off; the display only picks the speed.
  if (!simWiperSw) e.wiperMode = WIPER_OFF;          // TODO: DI1
  else if (e.wiperMode == WIPER_OFF) e.wiperMode = WIPER_INTERMITTENT;
  return e;
}

DisplayState fallbackRequest() {

  DisplayState f = requestValid ? request : DisplayState{};
  f.protoVersion = PROTOCOL_VERSION;
  f.hvacFlags    = HVAC_F_POWER | HVAC_F_AUTO | HVAC_F_AC;
  f.setpointF10  = FALLBACK_SETPOINT_F10;
  // Wipers: keep them running at the default speed if they were on,
  // never switch them on by themselves.
  f.wiperMode    = (lastActiveWiper == WIPER_OFF) ? WIPER_OFF : WIPER_LOW;
  // Exhaust: keep the last request (closed if we never had one).
  if (!requestValid) f.exhaustMode = EXHAUST_CLOSED;
  // Headlights: keep the last mode (low beam if we never had one).
  if (!requestValid || f.headlightMode >= HL_MODE_COUNT) f.headlightMode = HL_LOW;
  return f;
}

// -------------------------------------------------------------------------
// Send to display
// -------------------------------------------------------------------------

void sendVehicleStatus(const DisplayState &eff) {
  VehicleStatus s{};
  s.protoVersion = PROTOCOL_VERSION;

  // TODO: real inputs — DI7 high beam, DI5/DI6 turn, headlight sense, DI8 RUN...
  // TODO: headlight switch is a real input; lamp/door states from sense inputs.
  // Bench: when the switch is on, the lamps follow the requested mode.
  s.lampFlags = 0;
  if (simHeadlightSw) {
    switch (eff.headlightMode) {
      case HL_HIGH:     s.lampFlags = LAMP_PARK | LAMP_HEADLIGHTS | LAMP_HIGH_BEAM | LAMP_DOORS_UP; break;
      case HL_RUNNING:  s.lampFlags = LAMP_PARK; break;
      case HL_DOORS_UP: s.lampFlags = LAMP_DOORS_UP; break;
      default:          s.lampFlags = LAMP_PARK | LAMP_HEADLIGHTS | LAMP_DOORS_UP; break;  // HL_LOW
    }
  }
  s.powerFlags = simRun ? (PWR_ACC | PWR_RUN) : 0;
  if (simPhoneKey) s.powerFlags |= PWR_PHONE_KEY;   // TODO: phone-key challenge/response
  s.faultFlags = fallbackSeen ? FAULT_LINK_SEEN : 0;
  s.switchFlags = (simWiperSw ? SW_WIPER_ON : 0) | (exhaustInstalled ? SW_EXHAUST_INSTALLED : 0) |
                  (simHeadlightSw ? SW_HEADLIGHT_ON : 0);

  // TODO: DS18B20 / SHT45 / ECM CAN values. Simulated, slowly wandering:
  float t = millis() / 10000.0f;
  s.outsideF10   = (int16_t)(850 + 30 * sinf(t));
  s.cabinF10     = (int16_t)(760 + 20 * sinf(t * 0.7f));
  s.dischargeF10 = (int16_t)(550 + 50 * sinf(t * 1.3f));
  s.evapF10      = 380;
  s.coolantF10   = 1950;
  s.oilTempF10   = TEMP_INVALID;     // sensor not fitted yet
  s.cabinRH      = 45;
  s.fuelPct      = 62;
  s.oilPsi10     = 420;
  s.batteryMv    = 13900;

  // In AUTO the controller picks blower/mode itself; report what it chose.
  bool autoMode     = eff.hvacFlags & HVAC_F_AUTO;
  s.activeBlower    = autoMode ? 2 : eff.blower;      // TODO: from climate loop
  s.activeHvacMode  = autoMode ? (uint8_t)HVAC_VENT : eff.hvacMode;
  s.activeWiper     = eff.wiperMode;
  s.activeExhaust   = eff.exhaustMode;

  link.send(MSG_VEHICLE_STATUS, s);
}

// -------------------------------------------------------------------------
// DIC button emulator (opto outputs on the I/O carrier)
// -------------------------------------------------------------------------

void startDicPress(uint8_t button, bool longPress) {
#if ENABLE_DIC_OUTPUTS
  if (dicActivePin >= 0) digitalWrite(dicActivePin, LOW);  // finish any press in progress
  dicActivePin = DIC_PINS[button];
  digitalWrite(dicActivePin, HIGH);
  dicReleaseAt = millis() + (longPress ? DIC_HOLD_MS : DIC_TAP_MS);
#else
  (void)button; (void)longPress;
#endif
}

void serviceDic() {
  if (dicActivePin >= 0 && (int32_t)(millis() - dicReleaseAt) >= 0) {
    digitalWrite(dicActivePin, LOW);
    dicActivePin = -1;
  }
}

// -------------------------------------------------------------------------
// Bench console
// -------------------------------------------------------------------------

void handleConsole() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'h':
        simHeadlightSw = !simHeadlightSw;
        Serial.printf("[C3] headlight switch %s\n", simHeadlightSw ? "ON" : "OFF");
        break;
      case 'w':
        simWiperSw = !simWiperSw;
        Serial.printf("[C3] wiper switch %s\n", simWiperSw ? "ON" : "OFF");
        break;
      case 'k':
        simPhoneKey = !simPhoneKey;
        Serial.printf("[C3] phone key %s\n", simPhoneKey ? "PRESENT" : "absent");
        break;
      case 'x':
        exhaustInstalled = !exhaustInstalled;
        Serial.printf("[C3] exhaust %s\n", exhaustInstalled ? "installed" : "not installed");
        break;
      case 'r':
        simRun = !simRun;
        Serial.printf("[C3] RUN %s\n", simRun ? "ON" : "OFF");
        break;
      case 's': {
        const LinkStats &st = link.stats();
        Serial.printf("[C3] link %s, last rx %lu ms ago\n",
                      link.connected() ? "UP" : "DOWN", (unsigned long)link.msSinceLastRx());
        Serial.printf("     rx ok %lu  crc err %lu  framing err %lu  dup %lu\n",
                      st.rxFrames, st.rxCrcErrors, st.rxFramingErrors, st.rxDuplicates);
        Serial.printf("     tx %lu  retries %lu  dropped %lu  busy %lu\n",
                      st.txFrames, st.txRetries, st.txDropped, st.txBusy);
        break;
      }
      case '?':
        Serial.println("h=headlights  w=wiper sw  k=phone key  x=exhaust installed  r=RUN  s=stats");
        break;
      default:
        break;
    }
  }
}

void printRequest(const char *tag, const DisplayState &r) {
  static const char *wiper[] = {"OFF", "INT", "LOW", "HIGH"};
  static const char *exh[]   = {"CLOSED", "OPEN"};
  static const char *hl[]    = {"LOW", "HIGH", "RUNNING", "DOORS UP"};
  static const char *mode[]  = {"VENT", "BILEVEL", "FLOOR", "FLR+DEF", "DEFROST"};
  Serial.printf("[C3] %s hvac %s %s A/C:%s recirc:%s set %.1fF blower %u mode %s | wiper %s delay %u | exhaust %s | headlights %s\n",
                tag,
                (r.hvacFlags & HVAC_F_POWER) ? "ON" : "OFF",
                (r.hvacFlags & HVAC_F_AUTO) ? "AUTO" : "MAN",
                (r.hvacFlags & HVAC_F_AC) ? "y" : "n",
                (r.hvacFlags & HVAC_F_RECIRC) ? "y" : "n",
                r.setpointF10 / 10.0f, r.blower,
                r.hvacMode < HVAC_MODE_COUNT ? mode[r.hvacMode] : "?",
                r.wiperMode < WIPER_MODE_COUNT ? wiper[r.wiperMode] : "?", r.wiperDelay,
                r.exhaustMode < EXHAUST_MODE_COUNT ? exh[r.exhaustMode] : "?",
                r.headlightMode < HL_MODE_COUNT ? hl[r.headlightMode] : "?");
}
