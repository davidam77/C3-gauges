// C3LinkMessages.h — message definitions shared by the Teensy controller and
// the CrowPanel 1.28" rotary display.
//
// RULE: this file is the single source of truth for the link. Both sketches
// include the same copy (it lives in the C3Link Arduino library). If you change
// any struct, bump PROTOCOL_VERSION so a mismatched pair is detected at once.
//
// Both MCUs (Teensy 4.1 = ARM Cortex-M7, ESP32-S3 = Xtensa LX7) are
// little-endian, so the packed structs below go on the wire as-is.

#pragma once
#include <stdint.h>

namespace c3link {

constexpr uint8_t PROTOCOL_VERSION = 3;  // v3: headlight mode + wink

// ---------------------------------------------------------------------------
// Message type IDs
// ---------------------------------------------------------------------------
enum MsgType : uint8_t {
  MSG_ACK            = 0x01,  // either way; acknowledges a reliable frame (same SEQ)

  // Display -> Controller
  MSG_DISPLAY_STATE  = 0x10,  // full set of driver requests; periodic + on change
  MSG_DIC_BUTTON     = 0x11,  // one DIC button press (reliable, acked)
  MSG_HEADLIGHT_WINK = 0x12,  // wink the headlight doors once (reliable, no payload)

  // Controller -> Display
  MSG_VEHICLE_STATUS = 0x20,  // sensor values + lamp/ignition state; periodic

  // Reserved for later
  MSG_KEY_CHALLENGE  = 0x30,  // phone-as-key: controller -> display -> phone
  MSG_KEY_RESPONSE   = 0x31,  // phone-as-key: phone -> display -> controller
};

// Sentinels for "sensor not available / invalid".
constexpr int16_t  TEMP_INVALID = INT16_MIN;
constexpr uint8_t  U8_INVALID   = 0xFF;
constexpr uint16_t U16_INVALID  = 0xFFFF;

// ---------------------------------------------------------------------------
// Enumerations used inside payloads
// ---------------------------------------------------------------------------
enum HvacMode : uint8_t {   // air delivery (defrost + vent/floor actuators)
  HVAC_VENT = 0, HVAC_BILEVEL, HVAC_FLOOR, HVAC_FLOOR_DEFROST, HVAC_DEFROST,
  HVAC_MODE_COUNT
};

enum WiperMode : uint8_t {
  WIPER_OFF = 0, WIPER_INTERMITTENT, WIPER_LOW, WIPER_HIGH,
  WIPER_MODE_COUNT
};

enum ExhaustMode : uint8_t {   // display: "less Awesome" / "Awesome"
  EXHAUST_CLOSED = 0, EXHAUST_OPEN,
  EXHAUST_MODE_COUNT
};

enum HeadlightMode : uint8_t {   // used while the headlight switch is on
  HL_LOW = 0,        // doors up, low beam
  HL_HIGH,           // doors up, high beam
  HL_RUNNING,        // running lights only, doors down
  HL_DOORS_UP,       // doors up, lamps off
  HL_MODE_COUNT
};

enum DicButton : uint8_t {  // matches the 5 opto channels on the I/O carrier
  DIC_GAUGES = 0, DIC_TRIP, DIC_OPTION, DIC_RESET, DIC_FUEL,
  DIC_BUTTON_COUNT
};

// hvacFlags bits (DisplayState)
constexpr uint8_t HVAC_F_POWER   = 1 << 0;  // climate system on
constexpr uint8_t HVAC_F_AUTO    = 1 << 1;  // automatic blower/mode/blend
constexpr uint8_t HVAC_F_AC      = 1 << 2;  // A/C compressor allowed
constexpr uint8_t HVAC_F_RECIRC  = 1 << 3;  // recirculate cabin air

// lampFlags bits (VehicleStatus)
constexpr uint8_t LAMP_HEADLIGHTS = 1 << 0;  // head out on (use to dim screen)
constexpr uint8_t LAMP_PARK       = 1 << 1;
constexpr uint8_t LAMP_HIGH_BEAM  = 1 << 2;
constexpr uint8_t LAMP_TURN_LEFT  = 1 << 3;
constexpr uint8_t LAMP_TURN_RIGHT = 1 << 4;
constexpr uint8_t LAMP_DOORS_UP   = 1 << 5;  // headlight doors raised

// powerFlags bits (VehicleStatus)
constexpr uint8_t PWR_ACC         = 1 << 0;
constexpr uint8_t PWR_RUN         = 1 << 1;
constexpr uint8_t PWR_ENGINE_RUN  = 1 << 2;  // RPM > crank threshold (from ECM)
constexpr uint8_t PWR_SHUTDOWN    = 1 << 3;  // controller is about to cut power
constexpr uint8_t PWR_PHONE_KEY   = 1 << 4;  // controller has authenticated the phone key

// switchFlags bits (VehicleStatus) — physical switches / installed options
constexpr uint8_t SW_WIPER_ON          = 1 << 0;  // wiper rocker on -> Wipers menu shown
constexpr uint8_t SW_EXHAUST_INSTALLED = 1 << 1;  // valved exhaust fitted -> Exhaust menu shown
constexpr uint8_t SW_HEADLIGHT_ON      = 1 << 2;  // headlight switch on -> Headlights menu shown

// faultFlags bits (VehicleStatus)
constexpr uint8_t FAULT_ECM_CAN    = 1 << 0;  // no ECM frames on GMLAN
constexpr uint8_t FAULT_CLASS2     = 1 << 1;  // cluster link problem
constexpr uint8_t FAULT_TEMP_SENSE = 1 << 2;  // a 1-Wire / SHT45 sensor missing
constexpr uint8_t FAULT_HVAC_DRIVE = 1 << 3;  // motor driver not answering
constexpr uint8_t FAULT_LINK_SEEN  = 1 << 7;  // controller ran in fallback since last boot

// ---------------------------------------------------------------------------
// Payloads
// ---------------------------------------------------------------------------
#pragma pack(push, 1)

// Display -> Controller. The display always sends the COMPLETE request set,
// so a lost frame is healed by the next one; no per-setting acks needed.
struct DisplayState {
  uint8_t  protoVersion;   // = PROTOCOL_VERSION
  uint8_t  hvacFlags;      // HVAC_F_*
  int16_t  setpointF10;    // cabin setpoint, 0.1 °F (720 = 72.0 °F)
  uint8_t  blower;         // 0..4 manual speed (ignored when HVAC_F_AUTO)
  uint8_t  hvacMode;       // HvacMode (ignored when HVAC_F_AUTO)
  uint8_t  wiperMode;      // WiperMode
  uint8_t  wiperDelay;     // 1 (short) .. 10 (long) intermittent delay step
  uint8_t  exhaustMode;    // ExhaustMode
  uint8_t  screenBrightness; // 0..100 %, informational
  uint8_t  headlightMode;  // HeadlightMode
};

// Display -> Controller, reliable.
struct DicPress {
  uint8_t button;          // DicButton
  uint8_t longPress;       // 0 = tap (~150 ms), 1 = hold (~2 s, e.g. RESET)
};

// Controller -> Display.
struct VehicleStatus {
  uint8_t  protoVersion;
  uint8_t  lampFlags;      // LAMP_*
  uint8_t  powerFlags;     // PWR_*
  uint8_t  faultFlags;     // FAULT_*
  uint8_t  switchFlags;    // SW_*
  int16_t  outsideF10;     // 0.1 °F, TEMP_INVALID if unknown
  int16_t  cabinF10;
  int16_t  dischargeF10;
  int16_t  evapF10;
  int16_t  coolantF10;
  int16_t  oilTempF10;
  uint8_t  cabinRH;        // %, U8_INVALID if unknown
  uint8_t  fuelPct;        // %, U8_INVALID if unknown
  uint16_t oilPsi10;       // 0.1 psi, U16_INVALID if unknown
  uint16_t batteryMv;      // millivolts
  uint8_t  activeBlower;   // what the controller is actually running
  uint8_t  activeHvacMode; //   (differs from request in AUTO / fallback)
  uint8_t  activeWiper;
  uint8_t  activeExhaust;
};

#pragma pack(pop)

static_assert(sizeof(DisplayState)  == 11, "DisplayState size changed - bump PROTOCOL_VERSION");
static_assert(sizeof(DicPress)      == 2,  "DicPress size changed - bump PROTOCOL_VERSION");
static_assert(sizeof(VehicleStatus) == 27, "VehicleStatus size changed - bump PROTOCOL_VERSION");

// Defaults the controller applies when the display link is lost
// (Sheet1 "FALLBACK (option 1)").
constexpr int16_t FALLBACK_SETPOINT_F10 = 720;  // 72.0 °F, AUTO

}  // namespace c3link
