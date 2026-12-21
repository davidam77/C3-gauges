// Teensy_ClusterTest.ino — drive the C6 cluster over Class 2 through the
// XC68HC58 module. Based on the module designer's examples (j1850cluster.ino,
// j1850_write_example.ino, "known Frames.txt"), moved to the breadboard pins.
//
// Pins (Teensy Breadboard.xlsx):  CS = 10, RST = 30 (the examples use 8, but
// pin 8 is the display UART on this build), SCK 13 / MOSI 11 / MISO 12, all
// through the TXS0108E.
//
// XC68HC58 SPI exchange = 2 bytes: [J1850 data byte] [command byte]
//   0x12, 0x18  configure after reset (from the designer's examples)
//   0x14        first byte of a frame
//   0x04        middle byte
//   0x0C        last byte (module adds the CRC and ends the frame)
//   0x00, 0x02  read: returns a status byte, then a received byte
//
// Serial Monitor 115200. Keys:
//   s = sweep all gauges          l = all bus lamps on     b = all display blocks on
//   f = fuel 0/25/50/75/100 %     c = coolant step         o = oil pressure step
//   h = high-beam lamp on/off     k = keep-alive on/off    r = frame monitor on/off
//   p = power mode: OFF -> ACCESSORY -> RUN -> CRANK (starts in RUN)
//   w = warning-lamp-off messages on/off (airbag, ABS; repeated every second)  - CONFIRMED on the C6
//   x = add the next unknown lamp code to the lamp-off list: A6, 81, 82, 85
//       (each press adds one, so you can see which light it clears; 5th press clears the list)
//   a = start/stop the device-control scan   n = skip to the next scan step
//   d = raw read log: the next 200 status/data pairs from the module
//   ? = help
//
// Scan: sends the diagnostic "device control" message (6C 60 F1 AE <ID> FF..)
// for each ID from 0x00 to 0x3F and prints the cluster's answer:
//   "F1 60 EE <ID> .."         = accepted  (positive reply, AE + 0x40)
//   "F1 60 7F AE <ID> .. 31"   = rejected, 31 = out of range (seen for ID 0x20)
// Each ID stays on for 4 s so you can also watch the cluster, then is released.
//
// Power mode: on a real car the BCM (power mode master) tells the cluster the
// key position with "28 FF 40 06 <mode> <key> 0B" every 2 s. The cluster has no
// ignition pin, so without this it stays dark in "off/awake". Mode/key values
// are from captures of 2002-04 GM trucks (gmtnation.com, endjuser/rp2040-vpw).
//
// The frames for the gauges and lamps come from a 2003-07 GM truck cluster.
// The diagnostic commands (s, l, b) are generic GM and should work on the C6;
// the gauge/lamp frames may differ on the Corvette cluster - that's what this
// test finds out.

// Sketch version: bump on every change so the startup line shows which build is loaded.
#define SKETCH_VERSION "3.12"
#define SKETCH_DATE    "2026-12-20"

// Set to true BEFORE plugging into a real car's OBD port: the sketch then starts
// in Class 2 listen-only mode and never sends a single frame until you press L.
#define START_IN_LISTEN false

// At startup: turn on the 'w' warnings-off messages and replay the lamp-test
// steps that cleared the tire monitor, security light and column lock.
#define AUTO_CLEAR_AT_START true

// Ask the ECM for standard OBD values (like a scan tool) on GMLAN: PID 42 battery/module
// voltage and PID 2F fuel level, each once a second. This needs GMLAN in normal mode
// (the Teensy transmits the requests), so it switches off listen-only. ':pid off' stops it.
#define OBD_PID_POLL true

#include <SPI.h>
#include <FlexCAN_T4.h>
#include <EEPROM.h>

// Battery voltage: 12 V -> 10k -> pin 20 (A6) -> 2.2k -> GND, 0.1 uF pin 20 to GND.
// The GTO doesn't put battery voltage on GMLAN (checked 2026-12-20), so we measure it.
const uint8_t PIN_VBAT = 20;
const float VBAT_DIVIDER = (10.0f + 2.2f) / 2.2f;   // 5.545
const int EEPROM_VCAL_ADDR = 0;                     // float calibration factor
float vbatCal = 1.0f;                               // ':vcal <volts>' trims this
float vbatVolts = 0;                                // filtered reading
const float VBAT_MIN_VALID = 6.0f;                  // below this the divider is assumed not wired

// ------------------------------------------------------------ GMLAN (high speed, 500 kbps) on CAN1
// Waveshare SN65HVD230 #1: pin 22 = CAN TX, pin 23 = CAN RX. Starts LISTEN-ONLY:
// the Teensy sends nothing and doesn't even acknowledge frames. 'u' switches to
// normal mode (acknowledges frames so the cluster stops retrying, still sends nothing).
FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> gmlan;
bool gmlanListenOnly = true;
bool gmlanLog = false;                // 'g': print new IDs / data changes (off: counters flood it)
struct GmId { uint32_t id; uint8_t len; uint8_t buf[8]; uint8_t mn[8], mx[8], start[8]; uint32_t count; uint32_t firstMs, lastMs; };
const uint8_t GM_MAX_IDS = 64;
GmId gmIds[GM_MAX_IDS];
uint8_t gmIdCount = 0;
uint32_t gmTotal = 0, gmDropped = 0;

// Candidate GTO engine signals (from the 2026-12-19 logs, to be confirmed):
//   rpm     = 0x110 bytes 1-2 / 4
//   coolant = 0x510 byte 1 - 40 (deg C)
bool engineView = false;             // 'e': print rpm / coolant once a second
uint16_t gtoRpm = 0; int16_t gtoCoolantC = -999; uint8_t gto510b7 = 0;
uint8_t gtoCoolantRaw = 0; uint32_t gtoCoolantAt = 0;
bool coolantFromEngine = true;

// Oil pressure and fuel gauges driven from a chosen GMLAN byte. The GTO signals
// aren't identified yet, so the source is set from the serial monitor:
//   :oil 300 3          oil gauge follows GMLAN 0x300 byte 3
//   :oil 300 3 2 1 0    ... with gauge value = raw * 2 / 1 + 0
//   :oil off            back to the 'o' test value     (same for :fuel)
//   :show               list the current sources
struct GaugeSrc { const char *name; bool on; uint16_t id; uint8_t byteIdx; int16_t mul, div, offset; uint16_t raw; uint32_t at; bool wide; };
// Oil candidate (2026-12-20): 0x348 bytes 4-5 as one 16-bit value - 0 engine off,
// ~135 idle, ~506 at 2500 rpm, 0 after shutdown (looks like kPa).
// Cluster oil message is 4 kPa per count (test value 0x60 = 96 read ~55 psi), so / 4.
GaugeSrc oilSrc  = {"oil",  true,  0x348, 4, 1, 4, 0, 0, 0, true};
GaugeSrc fuelSrc = {"fuel", false, 0x000, 0, 1, 1, 0, 0, 0, false};
// Voltage: cluster message is 16-bit in 0.01 V (05 A0 = 14.40 V). 0x348 byte 1 was
// ruled out 2026-12-20 (35 -> 36 while the battery went 12.25 -> 14.05 V). Off = fixed 14.40 V.
GaugeSrc voltSrc = {"volt", false, 0x348, 1, 40, 1, 0, 0, 0, false};
GaugeSrc *gaugeSrcs[] = {&oilSrc, &fuelSrc, &voltSrc};

// OBD mode 1 requests to the ECM (v3.9). Request 7DF "02 01 <pid>", reply 7E8 "<len> 41 <pid> A [B]".
//   PID 42 control module voltage = (A*256 + B) / 1000 V
//   PID 2F fuel level             = A * 100 / 255 %
bool obdPoll = OBD_PID_POLL;
bool obdFuelGauge = true;             // fuel gauge follows PID 2F (same 0-255 scale as the cluster, confirmed); ':pid fuel off' = test value
// Last known fuel level is kept in EEPROM so the gauge starts there until the ECM answers.
// Saved at most once a minute, only with the key on (ECM voltage >= 10 V) and a change of 2+ counts,
// so the EEPROM sees a few writes per tank.
const int EEPROM_FUEL_ADDR = 4;       // byte 4 = fuel raw, byte 5 = 0xA5 when valid
bool fuelKnown = false;               // have a value (saved or from the ECM) to show
uint8_t fuelSaved = 0;
bool obdView = false;                 // ':pid' - print both readings every second
uint16_t obdMilliVolts = 0; uint32_t obdVoltAt = 0;
uint8_t obdFuelRaw = 0;     uint32_t obdFuelAt = 0;
uint32_t obdRequests = 0, obdReplies = 0;
const uint32_t OBD_FRESH_MS = 3000;   // older than this = ECM not answering, fall back
// Key off: the ECM answers PID 42 with 0.00 V and the gauge reads 0, like a real car (v3.10's
// 6 V filter was removed in v3.11 at David's request).
bool obdVoltFresh() { return obdVoltAt && millis() - obdVoltAt < OBD_FRESH_MS; }
bool obdFuelFresh() { return obdFuelAt && millis() - obdFuelAt < OBD_FRESH_MS; }

bool gaugeLive(const GaugeSrc &g) { return g.on && g.at; }   // hold last value once seen
uint8_t gaugeValue(const GaugeSrc &g, uint8_t manual) {
  // Fuel from PID 2F: raw 0-255 passed straight through (0 = empty, 255 = full).
  // Confirmed on the GTO 2026-12-20: ECM 20% (raw 50) read correctly on the cluster.
  if (&g == &fuelSrc && obdFuelGauge && fuelKnown) return obdFuelRaw;
  if (!gaugeLive(g)) return manual;
  int32_t v = (int32_t)g.raw * g.mul / (g.div ? g.div : 1) + g.offset;
  return (uint8_t)constrain(v, 0, 255);
}
// Voltage in 0.01 V for the cluster's 16-bit voltage message.
// Order: ECM PID 42 (if it answered in the last 3 s) -> measured battery voltage (pin 20)
//        -> GMLAN source if set -> fixed 14.40 V.
bool vbatValid() { return vbatVolts >= VBAT_MIN_VALID; }
uint16_t voltCentivolts() {
  if (obdPoll && obdVoltFresh()) return (uint16_t)constrain((obdMilliVolts + 5) / 10, 0, 2000);
  if (vbatValid()) return (uint16_t)constrain((int32_t)(vbatVolts * 100.0f + 0.5f), 0, 2000);
  if (!gaugeLive(voltSrc)) return 1440;
  int32_t v = (int32_t)voltSrc.raw * voltSrc.mul / (voltSrc.div ? voltSrc.div : 1) + voltSrc.offset;
  return (uint16_t)constrain(v, 0, 2000);
}
// Read pin 20 and filter: 16-sample average, then a slow running average so the
// needle moves like a real voltmeter.
void readVbat() {
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) sum += analogRead(PIN_VBAT);
  float v = (sum / 16.0f) * 3.3f / 4095.0f * VBAT_DIVIDER * vbatCal;
  vbatVolts = (vbatVolts < 1.0f) ? v : vbatVolts * 0.8f + v * 0.2f;
}
void printGaugeSrc(const GaugeSrc &g) {
  if (!g.on) { Serial.printf("  %-4s : test value (key)\n", g.name); return; }
  if (g.wide) Serial.printf("  %-4s : GMLAN 0x%03X bytes %u-%u (16-bit)", g.name, g.id, g.byteIdx, g.byteIdx + 1);
  else        Serial.printf("  %-4s : GMLAN 0x%03X byte %u", g.name, g.id, g.byteIdx);
  if (&g == &voltSrc)
    Serial.printf("  x%d/%d %+d   raw %u (0x%X) -> %u.%02u V%s\n", g.mul, g.div, g.offset, g.raw, g.raw,
                  voltCentivolts() / 100, voltCentivolts() % 100, gaugeLive(g) ? "" : "  (no data yet, sending 14.40 V)");
  else
    Serial.printf("  x%d/%d %+d   raw %u (0x%X) -> gauge %02X%s\n", g.mul, g.div, g.offset, g.raw, g.raw,
                  gaugeValue(g, 0), gaugeLive(g) ? "" : "  (no data yet)");
}       // 'E': coolant gauge follows the engine (when GMLAN data is fresh)
bool gtoRpmSeen = false;

const uint8_t PIN_CS  = 10;
const uint8_t PIN_RST = 30;
const uint8_t PIN_INT = 9;


SPISettings j1850Spi(100000, MSBFIRST, SPI_MODE3);   // as in the designer's examples

const uint8_t CMD_CONFIG = 0x18;
const uint8_t CMD_FIRST  = 0x14;
const uint8_t CMD_MIDDLE = 0x04;
const uint8_t CMD_LAST   = 0x0C;
const uint8_t CMD_READ   = 0x02;

struct PowerMode { const char *name; uint8_t mode; uint8_t key; };
const PowerMode POWER_MODES[] = {
  {"OFF",       0x01, 0x00},
  {"ACCESSORY", 0x06, 0x09},
  {"RUN",       0x07, 0x0B},
  {"CRANK",     0x08, 0x03},
};
const uint8_t POWER_MODE_COUNT = 4;
uint8_t powerIdx = 2;            // RUN
const uint32_t POWER_MODE_MS = 2000;

bool warnOff = AUTO_CLEAR_AT_START;
const uint8_t EXTRA_LAMPS[] = {0xA6, 0x81, 0x82, 0x85};   // codes the cluster keeps flagging
const uint8_t EXTRA_LAMP_COUNT = 4;
uint8_t extraLampsOn = 0;                                   // how many of EXTRA_LAMPS are being turned off

// 'y' source sweep: send lamp-off for all EXTRA_LAMPS from each source address in turn
bool srcSweep = false;
uint16_t sweepSrc = 0;
uint32_t sweepStepAt = 0;
const uint32_t SWEEP_STEP_MS = 2000;

// VIN: modules ask the PCM (mode 3C, physical) or the BCM (functional target FA)
// for the VIN; a missing or wrong VIN is a common cause of the security light.
// Formats from github.com/endjuser/rp2040-vpw. 'i' reads the VIN stored in the
// cluster and then uses it in the replies; until then a placeholder is used.
char vin[18] = "1G1YY24U155100001";   // placeholder (2005 Corvette format)
bool vinFromCluster = false;
bool vinReplies = true;                // 'v'
char clusterVin[18] = "?????????????????";

// The cluster also sends "C9 FA 60 30" over and over (a request we don't know).
// 'V' steps through candidate replies so we can see which one makes it stop.
uint8_t fa30Variant = 0;                // 0 = no reply
const uint8_t FA30_VARIANTS = 7;
const char *fa30Name(uint8_t v) {
  switch (v) {
    case 0: return "no reply";
    case 1: return "88 FB 40 30 00 00 00 00 (BCM, zeros)";
    case 2: return "88 FB 40 30 + VIN chars 13-16 (BCM)";
    case 3: return "88 FB 40 30 + VIN chars 9-12 (BCM)";
    case 4: return "88 FB 10 30 00 00 00 00 (PCM, zeros)";
    case 5: return "88 FB 10 30 + VIN chars 13-16 (PCM)";
    case 6: return "88 FB 40 30 FF FF FF FF (BCM)";
    default: return "?";
  }
}
void sendFrame(const uint8_t *b, size_t n, const char *label);
void sendFa30Reply() {
  if (fa30Variant == 0) return;
  uint8_t src = (fa30Variant == 4 || fa30Variant == 5) ? 0x10 : 0x40;
  uint8_t r[8] = {0x88, 0xFB, src, 0x30, 0, 0, 0, 0};
  if (fa30Variant == 2 || fa30Variant == 5) memcpy(r + 4, vin + 13, 4);
  if (fa30Variant == 3) memcpy(r + 4, vin + 9, 4);
  if (fa30Variant == 6) memset(r + 4, 0xFF, 4);
  sendFrame(r, 8, nullptr);
}
uint8_t clusterVinBlocks = 0;          // bit per block received (1..3)

// 'z' lamp-code sweep: turn on one lamp code at a time ("8A EA 40 A0 <code> <blink>")
// to find codes nobody has documented yet, such as the left and right turn signals.
bool lampSweep = false;
bool lampManual = false;              // '.' / ',' stepping: current code held on

// 'B' block test: turn on 10 not-yet-identified codes at once, wait for ']' to move on.
// Codes with a known effect (2026-12-19 lamp test) are left out.
const uint8_t KNOWN_CODES[] = {
  0x81, 0x83, 0x84, 0x85, 0x88, 0x89, 0x8C, 0x8D, 0x90, 0x94, 0x95, 0x96, 0x9A, 0x9C, 0x9D,
  0xA3, 0xAC, 0xAD, 0xAE, 0xB3, 0xB4, 0xB7, 0xB9, 0xBA, 0xC2, 0xC7, 0xCB, 0xCC, 0xCE,
  0xD5, 0xD6, 0xDD, 0xE9, 0xEE, 0xFA,
};
const uint8_t BLOCK_SIZE = 10;
uint8_t blockCodes[256];               // the unknown codes, in order
uint16_t blockCodeCount = 0;
int16_t blockIdx = -1;                 // current block (-1 = test off)
uint8_t blockMode = 0;                 // 0 = lamp codes (B), 1 = display secondary IDs (T), 2 = functional addresses (U)
// Mode 2: J2178-4 exterior-lamp structure - "Left Turn Sw." secondary ID 24, "Right Turn Sw." 21,
// extended address 01 = left side turn signal, 07 = right side. The primary (2nd byte) is unknown,
// so each address gets: 8A <addr> 40 A4 01 FF / 24 01 FF / A1 07 FF / 21 07 FF.
// Skipped: FF network control (power mode), FE, FA/FB (VIN), 6A/6B (OBD), 7A/7B (odometer), EA/EB (done).
const uint8_t TURN_PATTERNS[4][3] = {{0xA4, 0x01, 0xFF}, {0x24, 0x01, 0xFF}, {0xA1, 0x07, 0xFF}, {0x21, 0x07, 0xFF}};
bool skipAddress(uint8_t a) {
  return a == 0xFF || a == 0xFE || a == 0xFA || a == 0xFB || a == 0x6A || a == 0x6B ||
         a == 0x7A || a == 0x7B || a == 0xEA || a == 0xEB;
}
uint8_t blockBlink = 0x50;             // turn signals flash, so blink by default ('Z' toggles)
uint8_t lampSweepCode = 0x00;
uint8_t lampSweepBlink = 0x00;        // 'Z' toggles 00 (steady) / 50 (blink, per the truck notes)
uint32_t lampSweepAt = 0;
const uint32_t LAMP_SWEEP_MS = 3000;
const uint8_t LAMP_SWEEP_FIRST = 0x00, LAMP_SWEEP_LAST = 0xFF;   // 00-7F untested so far

// Replay of the lamp-test steps around each warning that cleared on 2026-12-19:
// the two codes before, then the code, then the next one - stepped exactly like
// pressing '.' (previous code off + next code on), each held CLEAR_HOLD_MS.
// 2026-12-20: the first step alone (AC on, then off) cleared all the DIC messages
// ("Service Tire Monitor", "Service Vehicle Soon", column lock) and they stayed
// cleared; the later steps only made the column-lock message flash. So: AC only.
struct ClearSeq { uint8_t codes[1]; const char *what; };
const ClearSeq CLEAR_SEQS[] = {
  {{0xAC}, "DIC messages"},
};
const uint8_t CLEAR_SEQ_COUNT = 1, CLEAR_STEPS = 1;
uint32_t clearHoldMs = 4000;           // ':hold <ms>' to change
int8_t clearPair = -1;                 // which sequence (-1 = not running)
uint8_t clearPhase = 0;                // which code in the sequence is on
uint32_t clearPhaseAt = 0, clearLastSend = 0;
uint32_t clearStartAt = 0;             // when to start (0 = not scheduled)

// Lamp state the cluster reports in "xx EB 60 20|22 <code>" frames (0 = unknown)
uint8_t lampState[256];

bool keepAlive = true;
bool monitor   = false;
bool scanning  = false;
uint8_t scanId = 0;
uint32_t scanStepAt = 0;
const uint32_t SCAN_STEP_MS = 4000;
const uint8_t SCAN_LAST_ID = 0x3F;
int rawLogLeft = 0;
// scan results: 0 = no answer, 1 = accepted, 2 = rejected
uint8_t scanResult[SCAN_LAST_ID + 1];
uint8_t scanNrc[SCAN_LAST_ID + 1];
bool highBeam  = false;
uint8_t fuel    = 0x80;
uint8_t coolant = 0x80;
uint8_t oil     = 0x40;

// ------------------------------------------------------------ module access

uint8_t xfer(uint8_t data, uint8_t cmd, uint8_t *status = nullptr) {
  SPI.beginTransaction(j1850Spi);
  digitalWrite(PIN_CS, LOW);
  delay(1);                          // timing from the working examples
  uint8_t s = SPI.transfer(data);
  uint8_t r = SPI.transfer(cmd);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
  delay(1);
  if (status) *status = s;
  return r;
}

// Faster exchange for draining the receive buffer (designer's note: 50-100 us).
uint8_t xferFast(uint8_t data, uint8_t cmd, uint8_t *status) {
  SPI.beginTransaction(j1850Spi);
  digitalWrite(PIN_CS, LOW);
  delayMicroseconds(100);
  uint8_t s = SPI.transfer(data);
  uint8_t r = SPI.transfer(cmd);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
  delayMicroseconds(100);
  *status = s;
  return r;
}

void pollReceive();
void pollGmlan();
// Completion code of the last frame WE sent, set by pollReceive when its echo
// comes back: 0x30 = sent OK, 0x60 = cut short. 0xFF = still waiting.
volatile uint8_t txResult = 0xFF;
bool class2Listen = START_IN_LISTEN;            // 'L': send NOTHING on Class 2, just log every frame (for recording a real C6)
uint32_t txRetries = 0, txFailures = 0;

// Send one Class 2 frame (header + data, no CRC: the module adds it).
// Waits for the module to report the frame done before returning, so frames
// never pile up in its transmit buffer, and retries a frame that was cut short.
void sendFrame(const uint8_t *b, size_t n, const char *label = nullptr) {
  if (n < 2 || class2Listen) return;
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    txResult = 0xFF;
    xfer(b[0], CMD_FIRST);
    for (size_t i = 1; i + 1 < n; i++) xfer(b[i], CMD_MIDDLE);
    xfer(b[n - 1], CMD_LAST);
    uint32_t t0 = millis();
    while (txResult == 0xFF && millis() - t0 < 40) { pollReceive(); pollGmlan(); }
    if (txResult != 0x60) break;               // done (or no echo seen: don't loop)
    txRetries++;
    if (attempt == 2) {
      txFailures++;
      Serial.printf("TX FAILED after 3 tries: %02X %02X ...\n", b[0], b[1]);
    }
  }
  if (label) {
    Serial.printf("TX %-22s", label);
    for (size_t i = 0; i < n; i++) Serial.printf(" %02X", b[i]);
    Serial.println();
  }
  // Keep draining the module's receive buffer while we wait, so a burst of
  // our own frames (each comes back as an echo) plus the cluster's traffic
  // can't overflow it.
  uint32_t t0 = millis();
  while (millis() - t0 < 5) { pollReceive(); pollGmlan(); }
}

template <size_t N> void send(const uint8_t (&b)[N], const char *label = nullptr) { sendFrame(b, N, label); }

void resetModule() {
  pinMode(PIN_CS, OUTPUT);
  digitalWrite(PIN_CS, HIGH);
  pinMode(PIN_RST, OUTPUT);
  digitalWrite(PIN_RST, LOW);
  delay(1000);
  digitalWrite(PIN_RST, HIGH);
  delay(50);
  uint8_t st;
  xfer(0x12, CMD_CONFIG, &st);
  Serial.printf("Module reset and configured (status %02X)\n", st);
}

// ------------------------------------------------------------ cluster messages

void sendKeepAlive() {
  const uint8_t pcm[] = {0xE8, 0xFF, 0x10, 0x03};
  const uint8_t bcm[] = {0xE8, 0xFF, 0x40, 0x03};
  send(pcm);
  send(bcm);
}

void sendPowerMode(bool announce = false) {
  const PowerMode &pm = POWER_MODES[powerIdx];
  const uint8_t f[] = {0x28, 0xFF, 0x40, 0x06, pm.mode, pm.key, 0x0B};
  send(f, announce ? pm.name : nullptr);
}

// "8A EA <source> 20 <lamp> 00" = lamp off (20) / on (A0), from the truck notes.
// Source is set to the module that normally owns the lamp.
// Lamp-off codes found in the 2026-12-19 lamp test (see "C6 cluster lamp codes.md"):
//   AE = tire monitor, C7 = security light, DD = "Service Column Lock", EE = ABS (2nd code)
const uint8_t WARN_OFF_CODES[] = {0xAE, 0xC7, 0xDD, 0xEE};
void sendWarningsOff() {
  const uint8_t airbag[] = {0x8A, 0xEA, 0x58, 0x20, 0x94, 0x00};   // SRS (0x58) -> airbag lamp off
  const uint8_t abs_[]   = {0x8A, 0xEA, 0x28, 0x20, 0x95, 0x00};   // ABS (0x28) -> ABS lamp off
  send(airbag);
  send(abs_);
  // Security indicator off, as a GM BCM sends it (priority 6A, not 8A), from a
  // GMTNation Class 2 capture: "6A EA 40 20 9E 00".
  const uint8_t security[] = {0x6A, 0xEA, 0x40, 0x20, 0x9E, 0x00};
  send(security);
  if (clearPair >= 0) return;            // don't fight the clear sequence while it holds codes on
  for (uint8_t c : WARN_OFF_CODES) {
    const uint8_t f[] = {0x8A, 0xEA, 0x40, 0x20, c, 0x00};          // sent as BCM, like the lamp test
    send(f);
  }
}

// Same message format for the codes whose owner module we don't know yet;
// sent as if from the BCM (0x40).
void sendExtraLampsOff() {
  for (uint8_t i = 0; i < extraLampsOn; i++) {
    const uint8_t f[] = {0x8A, 0xEA, 0x40, 0x20, EXTRA_LAMPS[i], 0x00};
    send(f);
  }
}

void sendSweepLampsOff() {
  for (uint8_t i = 0; i < EXTRA_LAMP_COUNT; i++) {
    const uint8_t f[] = {0x8A, 0xEA, (uint8_t)sweepSrc, 0x20, EXTRA_LAMPS[i], 0x00};
    send(f);
  }
}

void sweepStep() {
  sweepSrc++;
  if (sweepSrc == 0x60) sweepSrc++;          // skip the cluster's own address
  if (sweepSrc > 0xFF) {
    srcSweep = false;
    Serial.println("SOURCE SWEEP done");
    return;
  }
  Serial.printf("SRC 0x%02X\n", sweepSrc);
  sweepStepAt = millis();
}

const char *lampName(uint8_t c) {   // C6 cluster, from the 2026-12-19 lamp test
  switch (c) {
    case 0x81: return "\"Change Engine Oil\"";      case 0x83: return "low oil pressure";
    case 0x84: return "\"Check Oil Level\"";        case 0x85: return "\"Engine Overheated Stop Engine\"";
    case 0x88: return "skip-shift lamp";             case 0x89: return "\"Upshift Now\"";
    case 0x8C: return "cruise (8D showed \"Cruise Disengaged\")";
    case 0x90: return "seat belt lamp";              case 0x94: return "airbag lamp";
    case 0x95: return "ABS lamp";                    case 0x96: return "\"ABS Active\"";
    case 0x9A: return "\"Traction System Active\""; case 0x9C: return "\"Check Coolant Level\"";
    case 0x9D: return "\"Coolant Over Temp\"";      case 0xA3: return "\"Top Not Secure\"";
    case 0xAD: return "\"Service Ride Control\"";   case 0xAE: return "tire monitor (off clears it)";
    case 0xB3: return "\"Battery Saver Active\"";   case 0xB4: return "\"Hot Engine A/C Off\"";
    case 0xB7: return "\"Reduce Engine Power\"";    case 0xB9: return "\"Service A/C\"";
    case 0xBA: return "\"Service Electrical System\""; case 0xC2: return "\"Active Handling\"";
    case 0xC7: return "security lamp (off clears it)";
    case 0xCB: return "\"Transmission Hot Idle Engine\""; case 0xCC: return "\"Check Gas Cap\"";
    case 0xCE: return "\"Headlamps Suggested\"";    case 0xD5: return "\"Max Speed\"";
    case 0xD6: return "\"Service Transmission\"";   case 0xDD: return "\"Service Column Lock\" (off clears it)";
    case 0xE9: return "\"Engine Protection Reduce Engine RPM\""; case 0xEE: return "ABS lamp (2nd code)";
    case 0xFA: return "\"FOB Battery Low\"";
    default: return "";
  }
}

void sendLampCode(uint8_t code, bool on) {
  const uint8_t f[] = {0x8A, 0xEA, 0x40, (uint8_t)(on ? 0xA0 : 0x20), code, on ? lampSweepBlink : (uint8_t)0x00};
  send(f);
}

void lampSweepShow() {
  Serial.printf("LAMP CODE %02X ON %s %s\n", lampSweepCode, lampSweepBlink ? "(blink)" : "(steady)", lampName(lampSweepCode));
  lampSweepAt = millis();
  sendLampCode(lampSweepCode, true);
}

void lampStepManual(int dir) {
  bool wasActive = lampManual || lampSweep;
  lampSweep = false;                 // manual mode: the lamp stays on until the next step
  sendLampCode(lampSweepCode, false);
  if (wasActive) {                                   // first press shows the current code
    if (dir > 0) lampSweepCode = (lampSweepCode >= LAMP_SWEEP_LAST) ? LAMP_SWEEP_FIRST : lampSweepCode + 1;
    else         lampSweepCode = (lampSweepCode <= LAMP_SWEEP_FIRST) ? LAMP_SWEEP_LAST : lampSweepCode - 1;
  }
  lampManual = true;
  lampSweepShow();
}

bool isKnownCode(uint8_t c) { for (uint8_t k : KNOWN_CODES) if (k == c) return true; return false; }
void buildBlockList() {
  blockCodeCount = 0;
  for (uint16_t c = 0; c <= 0xFF; c++) {
    if (blockMode == 0 && isKnownCode((uint8_t)c)) continue;
    if (blockMode == 1 && (c == 0x20 || c == 0xA0)) continue;   // the lamp command itself
    if (blockMode == 2 && skipAddress((uint8_t)c)) continue;
    blockCodes[blockCodeCount++] = (uint8_t)c;
  }
}
uint8_t blockSize() { return blockMode == 2 ? 8 : BLOCK_SIZE; }      // 4 frames per address in mode 2
uint16_t blockCount() { return (blockCodeCount + blockSize() - 1) / blockSize(); }
void blockSend(int16_t b, bool on) {
  if (b < 0) return;
  for (uint16_t i = b * blockSize(); i < blockCodeCount && i < (uint16_t)(b + 1) * blockSize(); i++) {
    if (blockMode == 0) {
      const uint8_t f[] = {0x8A, 0xEA, 0x40, (uint8_t)(on ? 0xA0 : 0x20), blockCodes[i], on ? blockBlink : (uint8_t)0x00};
      send(f);
    } else if (blockMode == 2) {       // exterior-lamp turn patterns to this functional address
      for (const auto &tp : TURN_PATTERNS) {
        const uint8_t f[] = {0x8A, blockCodes[i], 0x40, tp[0], tp[1], (uint8_t)(on ? tp[2] : 0x00)};
        send(f);
      }
    } else {                           // "8A EA 40 <secondary ID> FF FF": all bits set, so any bit-mapped indicator lights
      const uint8_t f[] = {0x8A, 0xEA, 0x40, blockCodes[i], (uint8_t)(on ? 0xFF : 0x00), (uint8_t)(on ? 0xFF : 0x00)};
      send(f);
    }
  }
}
void blockShow() {
  if (blockMode == 0) Serial.printf("BLOCK %d of %u (%s):", blockIdx + 1, blockCount(), blockBlink ? "blink" : "steady");
  else if (blockMode == 1) Serial.printf("ID BLOCK %d of %u (8A EA 40 <id> FF FF), ids:", blockIdx + 1, blockCount());
  else Serial.printf("ADDRESS BLOCK %d of %u (8A <addr> 40 A4/24 01 FF, A1/21 07 FF), addresses:", blockIdx + 1, blockCount());
  for (uint16_t i = blockIdx * blockSize(); i < blockCodeCount && i < (uint16_t)(blockIdx + 1) * blockSize(); i++)
    Serial.printf(" %02X", blockCodes[i]);
  Serial.println(blockMode == 0 ? "   - arrows on?  ] next   [ back   B stop" :
                 blockMode == 1 ? "   - arrows on?  ] next   [ back   T stop" : "   - arrows on?  ] next   [ back   U stop");
}
void blockGo(int16_t b) {              // switch the current block off, the new one on
  blockSend(blockIdx, false);
  if (b < 0 || b >= (int16_t)blockCount()) {
    blockIdx = -1;
    Serial.println(b < 0 ? "BLOCK test stopped" : "BLOCK test done - all unknown codes checked");
    return;
  }
  blockIdx = b;
  blockSend(blockIdx, true);
  blockShow();
}

void lampSweepStep() {
  sendLampCode(lampSweepCode, false);
  if (lampSweepCode >= LAMP_SWEEP_LAST) { lampSweep = false; Serial.println("LAMP SWEEP done"); return; }
  lampSweepCode++;
  lampSweepShow();
}

void clearSeqStart() { clearPair = 0; clearPhase = 0; clearPhaseAt = millis(); clearLastSend = 0;
  Serial.printf("CLEAR: %s - code %02X on (hold %lu ms each)\n", CLEAR_SEQS[0].what, CLEAR_SEQS[0].codes[0], (unsigned long)clearHoldMs); }

void clearSeqRun() {
  if (clearStartAt && millis() >= clearStartAt) { clearStartAt = 0; clearSeqStart(); }
  if (clearPair < 0) return;
  const ClearSeq &cs = CLEAR_SEQS[clearPair];
  uint8_t cur = cs.codes[clearPhase];
  uint32_t now = millis();
  if (now - clearLastSend >= 1000) { clearLastSend = now; sendLampCode(cur, true); }    // hold the code on
  if (now - clearPhaseAt < clearHoldMs) return;
  sendLampCode(cur, false);                                                            // like pressing '.'
  if (clearPhase + 1 < CLEAR_STEPS) {
    clearPhase++; clearPhaseAt = now; clearLastSend = 0;
    sendLampCode(cs.codes[clearPhase], true);
    Serial.printf("CLEAR: %s - code %02X off, %02X on\n", cs.what, cur, cs.codes[clearPhase]);
    return;
  }
  Serial.printf("CLEAR: %s - code %02X off (did it clear?)\n", cs.what, cur);
  if (++clearPair >= CLEAR_SEQ_COUNT) { clearPair = -1; Serial.println("CLEAR: sequence done"); return; }
  clearPhase = 0; clearPhaseAt = now; clearLastSend = 0;
  Serial.printf("CLEAR: %s - code %02X on\n", CLEAR_SEQS[clearPair].what, CLEAR_SEQS[clearPair].codes[0]);
}

void sendGauges() {
  uint16_t cv = voltCentivolts();                                  // 0.01 V; 05 A0 = 14.40 V
  const uint8_t volts[]   = {0x88, 0x73, 0x40, 0x08, (uint8_t)(cv >> 8), (uint8_t)(cv & 0xFF)};
  const uint8_t fuelF[]   = {0xA8, 0x83, 0x10, 0x12, gaugeValue(fuelSrc, fuel)};
  // Same GM coding on both buses is assumed (deg C + 40); confirm against the gauge.
  // Once engine data has been seen, keep sending the last engine value (never the test
  // value) so the needle can't jump between the two; warn if the data goes stale.
  bool live = coolantFromEngine && gtoCoolantAt;
  static bool staleWarned = false;
  if (live && millis() - gtoCoolantAt > 3000) {
    if (!staleWarned) { Serial.println("WARNING: no GMLAN coolant (0x510) for 3 s - holding last value"); staleWarned = true; }
  } else staleWarned = false;
  const uint8_t coolF[]   = {0x68, 0x49, 0x10, 0x10, live ? gtoCoolantRaw : coolant};
  const uint8_t oilF[]    = {0xA8, 0x4B, 0x10, 0x11, gaugeValue(oilSrc, oil)};
  send(volts);
  send(fuelF);
  send(coolF);
  send(oilF);
}

void sweep() {
  const uint8_t f[] = {0x6C, 0x60, 0xF1, 0xAE, 0x20, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};
  send(f, "gauge sweep");
}
void allLamps() {
  const uint8_t f[] = {0x6C, 0x60, 0xF1, 0xAE, 0x11, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00};
  send(f, "all lamps on");
}
void allBlocks() {
  const uint8_t f[] = {0x6C, 0x60, 0xF1, 0xAE, 0x21, 0x88, 0x88, 0x00, 0x00, 0x00, 0x00};
  send(f, "all display blocks");
}
void sendHighBeam() {
  const uint8_t f[] = {0x8A, 0xEA, 0x10, (uint8_t)(highBeam ? 0xA0 : 0x20), 0x91, 0x00};
  send(f, highBeam ? "high beam ON" : "high beam OFF");
}

// ------------------------------------------------------------ receive / monitor
// Status byte from a read (from the 'd' raw logs, not a datasheet):
//   0x10            = nothing waiting
//   0x2x 0x4x 0x5x 0x8x = a data byte (0x80 can be the LAST data byte, so
//                     bit 7 alone does NOT mean end of frame)
//   0xD0 0xE0 0xF0  = end of frame (top two bits set); the data is the
//                     module's completion code, not a frame byte:
//                     30 = a frame we sent, 00 = a frame from another node,
//                     60 = our frame was cut short (seen once on a fuel frame)
uint8_t rxBuf[16];
uint8_t rxLen = 0;

bool rxEmpty(uint8_t st) { return st == 0x10 || st == 0x00 || st == 0xFF; }
bool rxEnd(uint8_t st)   { return (st & 0xC0) == 0xC0; }

void handleScanReply(const uint8_t *f, uint8_t n) {
  if (n >= 4 && f[1] == 0xF1 && f[2] == 0x60 && (f[3] == 0x44 || (f[3] == 0x7F && n >= 5 && f[4] == 0x04))) {
    Serial.print("cluster reply to clear codes:");
    for (uint8_t k = 0; k < n; k++) Serial.printf(" %02X", f[k]);
    Serial.println(f[3] == 0x44 ? "  (accepted)" : "  (rejected)");
  }
  // replies to our diagnostic requests come back addressed to the tool (F1) from the cluster (60)
  if (n < 5 || f[1] != 0xF1 || f[2] != 0x60) return;
  if (f[3] == 0xEE && f[4] <= SCAN_LAST_ID) {
    if (scanResult[f[4]] == 1) return;   // repeats of the held command: report once
    scanResult[f[4]] = 1;
    Serial.printf("  -> ID 0x%02X ACCEPTED by the cluster\n", f[4]);
  } else if (f[3] == 0x7F && n >= 6 && f[4] == 0xAE && f[5] <= SCAN_LAST_ID) {
    if (scanResult[f[5]] == 2) return;
    scanResult[f[5]] = 2;
    scanNrc[f[5]] = f[n - 1];        // NRC is the last frame byte
    Serial.printf("  -> ID 0x%02X rejected (code %02X)\n", f[5], f[n - 1]);
  }
}

// Cluster lamp status: "xx EB 60 20 <code>" = off, "xx EB 60 22 <code>" = on/fault.
// Prints only when a code changes, so it stays quiet.
void handleLampStatus(const uint8_t *f, uint8_t n) {
  if (n < 5 || f[1] != 0xEB || f[2] != 0x60) return;
  uint8_t code = f[4];
  uint8_t st = (f[3] == 0x22) ? 2 : (f[3] == 0x20 ? 1 : 3);
  if (lampState[code] == st) return;
  lampState[code] = st;
  Serial.printf("LAMP %02X -> %s", code, st == 2 ? "ON (22)" : st == 1 ? "OFF (20)" : "?");
  if (st == 3) Serial.printf(" (%02X)", f[3]);
  if (srcSweep) Serial.printf("   <-- during source sweep, SRC 0x%02X (or the one before)", sweepSrc);
  Serial.println();
}

// Requests other nodes (the cluster) send for the VIN; we answer as PCM / BCM.
void handleVinRequest(const uint8_t *f, uint8_t n) {
  // physical: "6C 10 <src> 3C <block>"  -> "6C <src> 10 7C <block> data"
  if (n >= 5 && f[1] == 0x10 && f[3] == 0x3C) {
    uint8_t blk = f[4];
    Serial.printf("VIN REQUEST to PCM from %02X, block %02X%s\n", f[2], blk, vinReplies ? " -> answering" : " (replies off)");
    if (!vinReplies) return;
    uint8_t r[12] = {0x6C, f[2], 0x10, 0x7C, blk};
    uint8_t len = 5;
    if (blk == 1)      { r[len++] = 0x00; for (int i = 0; i < 5; i++)  r[len++] = vin[i]; }
    else if (blk == 2) { for (int i = 5; i < 11; i++)  r[len++] = vin[i]; }
    else if (blk == 3) { for (int i = 11; i < 17; i++) r[len++] = vin[i]; }
    else return;
    sendFrame(r, len);
    return;
  }
  // functional: "xx FA <src> <sa> ..." -> "88 FB 40 <sa> <4 VIN bytes>"  (sa 1..5)
  if (n >= 4 && f[1] == 0xFA) {
    uint8_t sa = f[3];
    Serial.print("VIN REQUEST (functional FA), full frame:");
    for (uint8_t k = 0; k < n; k++) Serial.printf(" %02X", f[k]);
    if (sa == 0x30) {
      Serial.printf("  -> reply variant %u: %s\n", fa30Variant, fa30Name(fa30Variant));
      sendFa30Reply();
      return;
    }
    Serial.printf("%s\n", (vinReplies && sa >= 1 && sa <= 5) ? " -> answering" : " (not answered: format unknown)");
    if (!vinReplies || sa < 1 || sa > 5) return;
    uint8_t r[8] = {0x88, 0xFB, 0x40, sa};
    if (sa == 1) { r[4] = 0; r[5] = 0; r[6] = 0; r[7] = vin[0]; }
    else { int idx = 1 + 4 * (sa - 2); for (int i = 0; i < 4; i++) r[4 + i] = vin[idx + i]; }
    sendFrame(r, 8);
  }
}

// Replies to our own 'i' request: "6C F1 60 7C <block> data"
void handleClusterVin(const uint8_t *f, uint8_t n) {
  if (n < 6 || f[1] != 0xF1 || f[2] != 0x60 || f[3] != 0x7C) return;
  uint8_t blk = f[4];
  if (blk == 1 && n >= 11)      { memcpy(clusterVin, f + 6, 5); clusterVinBlocks |= 2; }
  else if (blk == 2 && n >= 11) { memcpy(clusterVin + 5, f + 5, 6); clusterVinBlocks |= 4; }
  else if (blk == 3 && n >= 11) { memcpy(clusterVin + 11, f + 5, 6); clusterVinBlocks |= 8; }
  else { Serial.printf("cluster VIN block %02X: unexpected length %u\n", blk, n); return; }
  Serial.printf("cluster VIN block %u received: %s\n", blk, clusterVin);
  if (clusterVinBlocks == 0x0E) {
    memcpy(vin, clusterVin, 17);
    vinFromCluster = true;
    Serial.printf("Cluster VIN = %s  (now used in VIN replies)\n", vin);
  }
}

void requestClusterVin() {
  clusterVinBlocks = 0;
  for (uint8_t b = 1; b <= 3; b++) {
    const uint8_t q[] = {0x6C, 0x60, 0xF1, 0x3C, b};
    send(q);
  }
  Serial.println("asked the cluster for its stored VIN (blocks 1-3)");
}

void pollReceive() {
  static bool busy = false;                  // a VIN reply sends from inside here
  if (busy) return;
  busy = true;
  struct Unbusy { bool &b; ~Unbusy() { b = false; } } unbusy{busy};
  for (int i = 0; i < 32; i++) {             // drain up to 32 bytes per call
    uint8_t st;
    uint8_t d = xferFast(0x00, CMD_READ, &st);
    if (rawLogLeft > 0) {
      rawLogLeft--;
      Serial.printf("raw %02X %02X\n", st, d);
    }
    if (rxEmpty(st)) return;
    if (!rxEnd(st)) {
      if (rxLen < sizeof(rxBuf)) rxBuf[rxLen++] = d;
      continue;
    }
    // end of frame: d is the completion code
    bool ours = (d == 0x30 || d == 0x60);
    if (ours) txResult = d;
    if (!ours) {
      handleScanReply(rxBuf, rxLen);
      handleLampStatus(rxBuf, rxLen);
      handleVinRequest(rxBuf, rxLen);
      handleClusterVin(rxBuf, rxLen);
    }
    if ((monitor || class2Listen) && !ours) {
      Serial.print("RX FRAME:");
      for (uint8_t k = 0; k < rxLen; k++) Serial.printf(" %02X", rxBuf[k]);
      Serial.printf("   (cc %02X)\n", d);
    }
    rxLen = 0;
  }
}

// ------------------------------------------------------------ GMLAN logger
void gmFrame(const CAN_message_t &m);
// Receive by interrupt into a 256-frame queue, so nothing is lost while the
// Teensy is busy sending a Class 2 frame (10-20 ms). gmlan.events() hands the
// queued frames to gmFrame().
void gmlanBegin() {
  gmlan.begin();
  gmlan.setBaudRate(500000, gmlanListenOnly ? LISTEN_ONLY : TX);
  gmlan.enableFIFO();
  gmlan.enableFIFOInterrupt();
  gmlan.onReceive(gmFrame);
}

void printCan(const char *tag, const CAN_message_t &m) {
  Serial.printf("%s 0x%03lX [%u]", tag, (unsigned long)m.id, m.len);
  for (uint8_t i = 0; i < m.len && i < 8; i++) Serial.printf(" %02X", m.buf[i]);
  Serial.println();
}

void gmFrame(const CAN_message_t &m) {
  {
    gmTotal++;
    if (m.id == 0x110 && m.len >= 3) { gtoRpm = ((m.buf[1] << 8) | m.buf[2]) / 4; gtoRpmSeen = true; }
    for (GaugeSrc *g : gaugeSrcs)
      if (g->on && m.id == g->id && g->byteIdx + (g->wide ? 1 : 0) < m.len) {
        g->raw = g->wide ? (uint16_t)((m.buf[g->byteIdx] << 8) | m.buf[g->byteIdx + 1]) : m.buf[g->byteIdx];
        g->at = millis();
      }
    if (m.id >= 0x7E8 && m.id <= 0x7EF && m.len >= 4 && m.buf[1] == 0x41) {   // OBD mode 1 reply
      if (m.buf[2] == 0x42 && m.buf[0] >= 4) { obdMilliVolts = (m.buf[3] << 8) | m.buf[4]; obdVoltAt = millis(); obdReplies++; }
      if (m.buf[2] == 0x2F && m.buf[0] >= 3) { obdFuelRaw = m.buf[3]; obdFuelAt = millis(); fuelKnown = true; obdReplies++; }
    }
    if (m.id == 0x510 && m.len >= 8) { gtoCoolantRaw = m.buf[1]; gtoCoolantC = (int16_t)m.buf[1] - 40; gto510b7 = m.buf[7]; gtoCoolantAt = millis(); }
    uint32_t now = millis();
    GmId *e = nullptr;
    for (uint8_t i = 0; i < gmIdCount; i++) if (gmIds[i].id == m.id) { e = &gmIds[i]; break; }
    if (!e) {
      if (gmIdCount >= GM_MAX_IDS) { gmDropped++; return; }
      e = &gmIds[gmIdCount++];
      e->id = m.id; e->len = m.len; memcpy(e->buf, m.buf, 8); memcpy(e->mn, m.buf, 8); memcpy(e->mx, m.buf, 8); memcpy(e->start, m.buf, 8);
      e->count = 1; e->firstMs = e->lastMs = now;
      if (gmlanLog) printCan("GM NEW ", m);
      return;
    }
    e->count++; e->lastMs = now;
    for (uint8_t k = 0; k < 8; k++) { if (m.buf[k] < e->mn[k]) e->mn[k] = m.buf[k]; if (m.buf[k] > e->mx[k]) e->mx[k] = m.buf[k]; }
    if (e->len != m.len || memcmp(e->buf, m.buf, m.len) != 0) {
      e->len = m.len; memcpy(e->buf, m.buf, 8);
      if (gmlanLog) printCan("GM CHG ", m);
    }
  }
}

void pollGmlan() { gmlan.events(); }

void obdRequest(uint8_t pid) {
  if (gmlanListenOnly) return;
  CAN_message_t m;
  m.id = 0x7DF; m.len = 8;
  const uint8_t d[8] = {0x02, 0x01, pid, 0x00, 0x00, 0x00, 0x00, 0x00};
  memcpy(m.buf, d, 8);
  if (gmlan.write(m) > 0) obdRequests++;
}
void obdStart() {
  obdPoll = true;
  if (gmlanListenOnly) { gmlanListenOnly = false; gmlanBegin(); }
  Serial.println("OBD requests ON: asking the ECM for PID 42 (voltage) and 2F (fuel) once a second - GMLAN now NORMAL mode");
}
const char *voltSourceName() {
  if (obdPoll && obdVoltFresh()) return "ECM PID 42";
  if (vbatValid()) return "pin 20";
  return gaugeLive(voltSrc) ? "GMLAN byte" : "fixed 14.40";
}
void printObd() {
  Serial.printf("OBD  ECM voltage ");
  if (obdVoltAt) Serial.printf("%u.%02u V (%lu ms ago)", obdMilliVolts / 1000, (obdMilliVolts % 1000) / 10, (unsigned long)(millis() - obdVoltAt));
  else Serial.print("no reply yet");
  Serial.print("   fuel ");
  if (obdFuelAt) Serial.printf("%u%% (raw %u)", (unsigned)(obdFuelRaw * 100 + 127) / 255, obdFuelRaw);
  else if (fuelKnown) Serial.printf("no reply yet, showing saved %u%% (raw %u)", (unsigned)(obdFuelRaw * 100 + 127) / 255, obdFuelRaw);
  else Serial.print("no reply yet");
  Serial.printf("   pin 20 %.2f V   gauge %u.%02u V from %s   [%lu req / %lu replies]\n", vbatVolts,
                voltCentivolts() / 100, voltCentivolts() % 100, voltSourceName(),
                (unsigned long)obdRequests, (unsigned long)obdReplies);
}

// ':watch' - start a fresh observation window: remember every byte's current value.
uint32_t watchStartMs = 0;
void gmlanWatch() {
  for (uint8_t i = 0; i < gmIdCount; i++) {
    GmId &e = gmIds[i];
    memcpy(e.mn, e.buf, 8); memcpy(e.mx, e.buf, 8); memcpy(e.start, e.buf, 8);
    e.count = 0; e.firstMs = millis();
  }
  watchStartMs = millis();
  Serial.printf("WATCH started (%u GMLAN message IDs). Do the action, then type :changes\n", gmIdCount);
  if (!gmIdCount) Serial.println("  (no GMLAN messages received yet - check the CAN wiring and that the key is on)");
}

// ':changes' - only the bytes that changed since ':watch': value at start, now, and the range.
void gmlanChanges() {
  Serial.printf("CHANGES in the last %lu s (since :watch):\n", (unsigned long)((millis() - watchStartMs) / 1000));
  uint16_t lines = 0;
  for (uint8_t i = 0; i < gmIdCount; i++) {
    const GmId &e = gmIds[i];
    for (uint8_t k = 0; k < e.len && k < 8; k++) {
      if (e.mn[k] == e.mx[k]) continue;
      Serial.printf("  0x%03lX byte %u:  start %02X  now %02X  range %02X-%02X\n",
                    (unsigned long)e.id, k, e.start[k], e.buf[k], e.mn[k], e.mx[k]);
      lines++;
    }
  }
  if (!lines) Serial.println("  nothing changed");
  if (!gmIdCount) Serial.println("  (no GMLAN messages received - check the CAN wiring and that the key is on)");
}

void gmlanSummary() {
  Serial.printf("GMLAN (%s): %lu frames, %u IDs%s\n", gmlanListenOnly ? "listen-only" : "normal/ACK",
                (unsigned long)gmTotal, gmIdCount, gmDropped ? " (table full)" : "");
  for (uint8_t i = 0; i < gmIdCount; i++) {
    const GmId &e = gmIds[i];
    uint32_t span = e.lastMs - e.firstMs;
    Serial.printf("  0x%03lX [%u]", (unsigned long)e.id, e.len);
    for (uint8_t k = 0; k < e.len && k < 8; k++) Serial.printf(" %02X", e.buf[k]);
    for (uint8_t k = e.len; k < 8; k++) Serial.print("   ");
    Serial.printf("  x%lu", (unsigned long)e.count);
    if (e.count > 1) Serial.printf("  every ~%lu ms", (unsigned long)(span / (e.count - 1)));
    Serial.println();
    bool any = false;
    for (uint8_t k = 0; k < e.len && k < 8; k++) if (e.mn[k] != e.mx[k]) {
      if (!any) { Serial.print("        varies:"); any = true; }
      Serial.printf("  b%u %02X-%02X", k, e.mn[k], e.mx[k]);
    }
    if (any) Serial.println();
  }
}

// ------------------------------------------------------------ device-control scan
void sendDeviceControl(uint8_t id, uint8_t fill) {
  const uint8_t f[] = {0x6C, 0x60, 0xF1, 0xAE, id, fill, fill, fill, fill, fill, fill};
  send(f);
}

void scanStep() {
  if (scanId > 0) sendDeviceControl(scanId - 1, 0x00);     // release the previous one
  if (scanId > SCAN_LAST_ID) {
    scanning = false;
    Serial.print("SCAN done. Accepted IDs:");
    for (int i = 0; i <= SCAN_LAST_ID; i++) if (scanResult[i] == 1) Serial.printf(" %02X", i);
    Serial.println();
    Serial.print("No answer:");
    for (int i = 0; i <= SCAN_LAST_ID; i++) if (scanResult[i] == 0) Serial.printf(" %02X", i);
    Serial.println();
    return;
  }
  Serial.printf("SCAN ID 0x%02X  (watch the cluster for 4 s)\n", scanId);
  sendDeviceControl(scanId, 0xFF);
  scanId++;
  scanStepAt = millis();
}

void help();
// ':' commands typed in the serial monitor (send with a newline).
void runCommand(char *line) {
  char *cmd = strtok(line, " ");
  if (!cmd) return;
  if (!strcmp(cmd, "show")) {
    Serial.println("Gauge sources:");
    Serial.printf("  cool : %s\n", coolantFromEngine ? "GMLAN 0x510 byte 1 (E)" : "test value");
    if (obdPoll) Serial.printf("  volt : ECM PID 42 %s, then pin 20 - now from %s\n", obdVoltFresh() ? "answering" : "NOT answering", voltSourceName());
    if (obdFuelGauge) Serial.printf("  fuel : ECM PID 2F %s\n", obdFuelAt ? "answering" : fuelKnown ? "no reply yet - showing last saved level" : "no reply yet");
    if (vbatValid()) Serial.printf("  volt : %smeasured on pin 20: %.2f V (cal %.4f)\n", obdPoll ? "fallback " : "", vbatVolts, vbatCal);
    else Serial.printf("  volt : pin 20 reads %.2f V - divider not wired? using %s\n", vbatVolts, voltSrc.on ? "the GMLAN source below" : "fixed 14.40 V");
    for (GaugeSrc *g : gaugeSrcs) if ((g != &voltSrc || voltSrc.on) && !(g == &fuelSrc && obdFuelGauge)) printGaugeSrc(*g);
    return;
  }
  for (GaugeSrc *g : gaugeSrcs) {
    if (strcmp(cmd, g->name)) continue;
    char *a = strtok(nullptr, " ");
    if (!a) { printGaugeSrc(*g); return; }
    if (!strcmp(a, "off")) { g->on = false; Serial.printf("%s gauge: test value\n", g->name); return; }
    char *b = strtok(nullptr, " ");
    if (!b) { Serial.println("usage: :oil <id hex> <byte or 4-5> [mul] [div] [offset]   or  :oil off"); return; }
    g->id = (uint16_t)strtoul(a, nullptr, 16);
    g->byteIdx = (uint8_t)atoi(b);
    g->wide = strchr(b, '-') != nullptr;          // "4-5" = bytes 4 and 5 as one 16-bit value
    char *t;
    g->mul = (t = strtok(nullptr, " ")) ? atoi(t) : 1;
    g->div = (t = strtok(nullptr, " ")) ? atoi(t) : 1;
    g->offset = (t = strtok(nullptr, " ")) ? atoi(t) : 0;
    g->on = true; g->at = 0;
    Serial.printf("%s gauge now follows ", g->name);
    printGaugeSrc(*g);
    return;
  }
  if (!strcmp(cmd, "pid")) {                // :pid  live readout   :pid on|off   :pid fuel on|off
    char *a = strtok(nullptr, " ");
    if (!a) { obdView = !obdView; Serial.printf("OBD readout %s\n", obdView ? "ON (every second)" : "OFF"); if (obdView) printObd(); return; }
    if (!strcmp(a, "on")) { obdStart(); return; }
    if (!strcmp(a, "off")) { obdPoll = false; Serial.println("OBD requests OFF - voltage gauge back to pin 20 / fixed (press u for listen-only)"); return; }
    if (!strcmp(a, "fuel")) {
      char *b = strtok(nullptr, " ");
      obdFuelGauge = b ? !strcmp(b, "on") : !obdFuelGauge;
      Serial.printf("fuel gauge %s\n", obdFuelGauge ? "follows ECM PID 2F (raw 0-255 straight through)" : "back to its normal source");
      return;
    }
    Serial.println("usage: :pid   :pid on   :pid off   :pid fuel on|off");
    return;
  }
  if (!strcmp(cmd, "send")) {               // :send 6A EA 40 20 9E 00   raw Class 2 frame (no CRC)
    uint8_t f[12]; uint8_t n = 0; char *t;
    while (n < sizeof(f) && (t = strtok(nullptr, " "))) f[n++] = (uint8_t)strtoul(t, nullptr, 16);
    if (n < 3) { Serial.println("usage: :send <hex bytes>   e.g. :send 6A EA 40 20 9E 00"); return; }
    sendFrame(f, n);
    Serial.print("sent:"); for (uint8_t k = 0; k < n; k++) Serial.printf(" %02X", f[k]); Serial.println();
    return;
  }
  if (!strcmp(cmd, "vcal")) {               // :vcal <multimeter volts>  calibrate the battery reading
    char *a = strtok(nullptr, " ");
    if (!a) { Serial.printf("battery %.2f V (cal %.4f). Usage: :vcal <volts on your multimeter>   :vcal reset\n", vbatVolts, vbatCal); return; }
    if (!strcmp(a, "reset")) vbatCal = 1.0f;
    else {
      float target = atof(a);
      if (target < 6 || target > 18 || !vbatValid()) { Serial.println("vcal: need a real reading (6-18 V) with the divider wired"); return; }
      vbatCal = vbatCal * target / vbatVolts;
      vbatVolts = target;
    }
    EEPROM.put(EEPROM_VCAL_ADDR, vbatCal);
    Serial.printf("battery calibration %.4f saved - reading now %.2f V\n", vbatCal, vbatVolts);
    return;
  }
  if (!strcmp(cmd, "watch"))   { gmlanWatch(); return; }
  if (!strcmp(cmd, "changes")) { gmlanChanges(); return; }
  if (!strcmp(cmd, "gmlan"))   { gmlanSummary(); Serial.printf("Class 2 TX: %lu retries, %lu failures\n", (unsigned long)txRetries, (unsigned long)txFailures); return; }
  if (!strcmp(cmd, "help"))    { help(); return; }
  if (!strcmp(cmd, "hold")) {              // :hold <ms>  time each code is held in the clear sequence
    char *a = strtok(nullptr, " ");
    if (a) clearHoldMs = (uint32_t)atol(a);
    Serial.printf("clear-sequence hold = %lu ms\n", (unsigned long)clearHoldMs);
    return;
  }
  if (!strcmp(cmd, "lamp")) {              // :lamp <code> on|off|blink [src]
    char *a = strtok(nullptr, " "), *b = strtok(nullptr, " "), *c = strtok(nullptr, " ");
    if (!a || !b) { Serial.println("usage: :lamp <code hex> on|off|blink [source hex, default 40]"); return; }
    uint8_t code = (uint8_t)strtoul(a, nullptr, 16);
    uint8_t src  = c ? (uint8_t)strtoul(c, nullptr, 16) : 0x40;
    bool on = strcmp(b, "off") != 0;
    uint8_t f[] = {0x8A, 0xEA, src, (uint8_t)(on ? 0xA0 : 0x20), code, (uint8_t)(!strcmp(b, "blink") ? 0x50 : 0x00)};
    sendFrame(f, 6);
    Serial.printf("sent lamp %02X %s from %02X: %02X %02X %02X %02X %02X %02X\n", code, b, src, f[0], f[1], f[2], f[3], f[4], f[5]);
    return;
  }
  Serial.printf("unknown command ':%s' - type ? for the list\n", cmd);
}

void help() {
  Serial.printf("\n=== Teensy_ClusterTest v%s ===   (single keys act at once; ':' commands need Enter)\n", SKETCH_VERSION);
  Serial.println("FINDING ENGINE SIGNALS ON GMLAN");
  Serial.println("  :watch            start watching (remembers every byte now)");
  Serial.println("  :changes          list only the bytes that changed since :watch");
  Serial.println("  :gmlan            full list of every GMLAN message");
  Serial.println("  e                 live rpm / coolant readout on/off");
  Serial.println("GAUGES");
  Serial.println("  :show             where each gauge gets its value");
  Serial.println("  :oil <id> <byte> [mul] [div] [offset]   oil gauge follows a GMLAN byte  (:oil off)");
  Serial.println("                    use 4-5 for a 16-bit value, e.g. :oil 348 4-5 1 4");
  Serial.println("  :fuel <id> <byte> [mul] [div] [offset]  fuel gauge follows a GMLAN byte (:fuel off)");
  Serial.println("  :vcal <volts>      calibrate the battery voltage (pin 20) to your multimeter, saved");
  Serial.println("  :pid              ECM voltage (PID 42) / fuel (PID 2F) readout on/off   :pid on|off  requests");
  Serial.println("  :pid fuel on|off  fuel gauge follows ECM PID 2F");
  Serial.println("  E                 coolant gauge follows engine on/off");
  Serial.println("  f / c / o         step the fuel / coolant / oil test values");
  Serial.println("WARNINGS AND LAMPS");
  Serial.println("  w                 warnings-off messages on/off (on at startup)");
  Serial.println("  W                 run the DIC-message clear again");
  Serial.println("  . / ,             lamp test: next / previous code     0  lamp test off");
  Serial.println("  B                 block test: 10 unknown codes at a time   ] next block  [ back  B stop");
  Serial.println("  T                 turn-signal search: 10 display IDs at a time (8A EA 40 <id> FF FF)  T stop");
  Serial.println("  U                 turn-signal search by address: 8 addresses at a time, J2178 turn patterns  U stop");
  Serial.println("  :send <hex bytes> send any Class 2 frame, e.g. :send 6A EA 40 20 9E 00");
  Serial.println("  z                 automatic lamp sweep 00-FF          Z  steady / blink (all lamp tests)");
  Serial.println("  :lamp <code> on|off|blink [src]                       h  high beam on/off");
  Serial.println("  C                 clear the cluster's stored trouble codes");
  Serial.println("POWER AND BUS");
  Serial.println("  p                 next power mode (RUN/CRANK/OFF/ACC)  k  keep-alive on/off");
  Serial.println("  L                 Class 2 listen-only (send nothing) - for recording a real car");
  Serial.println("  u                 GMLAN listen-only / acknowledge");
  Serial.println("  r                 show Class 2 frames from the cluster   g  log every GMLAN change");
  Serial.println("OTHER TESTS");
  Serial.println("  s sweep  l all lamps  b display blocks  a/n diagnostic scan  x/y lamp-off experiments");
  Serial.println("  i read cluster VIN  v VIN replies on/off  V next 'FA 30' reply  d raw read log");
  Serial.println("  ?                 this list");
}

// ------------------------------------------------------------ setup / loop

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}
  Serial.printf("C6 cluster Class 2 test  v%s (%s, built %s %s)\n", SKETCH_VERSION, SKETCH_DATE, __DATE__, __TIME__);
  if (class2Listen) Serial.println("*** STARTED IN CLASS 2 LISTEN-ONLY MODE (START_IN_LISTEN) - nothing will be sent ***");
  if (CrashReport) {                  // Teensy 4 reboots itself after a crash; this says why
    Serial.println("*** The Teensy restarted after a crash: ***");
    Serial.print(CrashReport);
  }
  pinMode(PIN_INT, INPUT);
  pinMode(PIN_VBAT, INPUT_PULLDOWN);  // reads ~0 V if the divider isn't wired (2.2k swamps the pull-down)
  analogReadResolution(12);
  EEPROM.get(EEPROM_VCAL_ADDR, vbatCal);
  if (!(vbatCal > 0.8f && vbatCal < 1.2f)) vbatCal = 1.0f;   // blank or bad EEPROM
  for (int i = 0; i < 5; i++) readVbat();
  uint8_t fuelMark = 0;
  EEPROM.get(EEPROM_FUEL_ADDR, fuelSaved);
  EEPROM.get(EEPROM_FUEL_ADDR + 1, fuelMark);
  if (fuelMark == 0xA5) { obdFuelRaw = fuelSaved; fuelKnown = true;
    Serial.printf("Fuel gauge starts at last saved level %u%% (raw %u)\n", (unsigned)(fuelSaved * 100 + 127) / 255, fuelSaved); }
  SPI.begin();
  resetModule();
  gmlanBegin();
  Serial.println("GMLAN on CAN1 at 500 kbps, LISTEN-ONLY");
  if (obdPoll) obdStart();
  sendPowerMode(true);
  help();
  if (AUTO_CLEAR_AT_START) {
    clearStartAt = millis() + 4000;    // give the cluster time to wake and raise its warnings first
    Serial.printf("Warnings-off messages ON; warning-clear sequence starts in 4 s (about %lu s long)\n", (unsigned long)(clearHoldMs * CLEAR_STEPS * CLEAR_SEQ_COUNT / 1000));
  }
}

void loop() {
  static uint32_t lastKeep = 0, lastGauge = 0, lastRead = 0, lastPower = 0;
  uint32_t now = millis();

  if (now - lastPower >= POWER_MODE_MS) {
    lastPower = now;
    sendPowerMode();
  }
  clearSeqRun();
  static uint32_t lastObd = 0, lastObdView = 0;
  static bool obdFuelTurn = false;
  if (obdPoll && now - lastObd >= 500) {              // alternate: each PID once a second
    lastObd = now;
    obdRequest(obdFuelTurn ? 0x2F : 0x42);
    obdFuelTurn = !obdFuelTurn;
  }
  static uint32_t lastFuelSave = 0;
  if (now - lastFuelSave >= 60000) {
    lastFuelSave = now;
    uint8_t mark = 0; EEPROM.get(EEPROM_FUEL_ADDR + 1, mark);
    if (obdFuelFresh() && obdVoltFresh() && obdMilliVolts >= 10000 &&
        (mark != 0xA5 || abs((int)obdFuelRaw - (int)fuelSaved) >= 2)) {
      fuelSaved = obdFuelRaw;
      EEPROM.put(EEPROM_FUEL_ADDR, fuelSaved);
      EEPROM.put(EEPROM_FUEL_ADDR + 1, (uint8_t)0xA5);
    }
  }
  if (obdView && now - lastObdView >= 1000) { lastObdView = now; printObd(); }
  static uint32_t lastVbat = 0;
  if (now - lastVbat >= 100) { lastVbat = now; readVbat(); }
  static uint32_t lastWarn = 0;
  if ((warnOff || extraLampsOn) && now - lastWarn >= 1000) {
    lastWarn = now;
    if (warnOff) sendWarningsOff();
    sendExtraLampsOff();
  }
  static uint32_t lastBlockSend = 0;
  if (blockIdx >= 0 && now - lastBlockSend >= 1000) { lastBlockSend = now; blockSend(blockIdx, true); }
  static uint32_t lastLampSend = 0;
  if (lampManual && now - lastLampSend >= 1000) { lastLampSend = now; sendLampCode(lampSweepCode, true); }
  if (lampSweep) {
    if (now - lastLampSend >= 1000) { lastLampSend = now; sendLampCode(lampSweepCode, true); }
    if (now - lampSweepAt >= LAMP_SWEEP_MS) lampSweepStep();
  }
  static uint32_t lastSweepSend = 0;
  if (srcSweep) {
    if (now - lastSweepSend >= 500) { lastSweepSend = now; sendSweepLampsOff(); }
    if (now - sweepStepAt >= SWEEP_STEP_MS) sweepStep();
  }

  if (keepAlive && now - lastKeep >= 250) {
    lastKeep = now;
    sendKeepAlive();
  }
  if (keepAlive && now - lastGauge >= 500) {
    lastGauge = now;
    sendGauges();
  }

  // Drain the module's receive buffer; it fills with every frame on the bus,
  // including our own. Frames are printed only with the monitor on.
  if (now - lastRead >= 5) {
    lastRead = now;
    pollReceive();
  }

  if (scanning && millis() - scanStepAt >= SCAN_STEP_MS) scanStep();
  static uint32_t lastEngine = 0;
  if (engineView && now - lastEngine >= 1000) {
    lastEngine = now;
    if (gtoRpmSeen) Serial.printf("ENGINE  rpm %u   coolant %d C (%d F)   0x510 b7 %02X (%d C?)\n",
                                  gtoRpm, gtoCoolantC, gtoCoolantC * 9 / 5 + 32, gto510b7, (int)gto510b7 - 40);
    else Serial.println("ENGINE  no 0x110 frames seen yet");
    Serial.printf("        battery %.2f V (pin 20)%s -> gauge %u.%02u V from %s\n", vbatVolts, vbatValid() ? "" : " - not wired?",
                  voltCentivolts() / 100, voltCentivolts() % 100, voltSourceName());
    for (GaugeSrc *g : gaugeSrcs)
      if (g->on) {
        if (g == &voltSrc) Serial.printf("        %s raw %u (0x%02X)", g->name, g->raw, g->raw);
        else Serial.printf("        %s raw %u -> gauge %02X (%u)", g->name, g->raw, gaugeValue(*g, 0), gaugeValue(*g, 0));
        if (g == &oilSrc) Serial.printf("  = %u psi on the gauge", (unsigned)(gaugeValue(*g, 0) * 4 * 145 / 1000));
        if (g == &voltSrc) Serial.printf("  = %u.%02u V on the gauge", voltCentivolts() / 100, voltCentivolts() % 100);
        Serial.println(gaugeLive(*g) ? "" : " (no data)");
      }
  }
  pollGmlan();
  // Hold the current scan ID: repeat the command plus a tester-present every
  // 500 ms, in case the cluster drops a device-control command after a moment.
  static uint32_t lastHold = 0;
  if (scanning && scanId > 0 && now - lastHold >= 500) {
    lastHold = now;
    const uint8_t testerPresent[] = {0x8C, 0xFE, 0xF1, 0x3F};
    send(testerPresent);
    sendDeviceControl(scanId - 1, 0xFF);
  }

  static char cmdBuf[48];
  static int8_t cmdLen = -1;               // -1 = not in a ':' command
  while (Serial.available()) {
    char c = Serial.read();
    if (cmdLen >= 0) {                     // collecting a ':' command line
      if (c == '\n' || c == '\r') {
        cmdBuf[cmdLen] = 0;
        if (cmdLen) runCommand(cmdBuf);
        cmdLen = -1;
      } else if (cmdLen < (int8_t)sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = c;
      continue;
    }
    if (c == ':') { cmdLen = 0; continue; }
    switch (c) {
      case 's': sweep(); break;
      case 'l': allLamps(); break;
      case 'b': allBlocks(); break;
      case 'f': fuel = (fuel >= 0xFF) ? 0x00 : (uint8_t)min(0xFF, fuel + 0x40);
                Serial.printf("fuel %02X\n", fuel); break;
      case 'c': coolant += 0x20; Serial.printf("coolant test value %02X%s\n", coolant, coolantFromEngine ? " (ignored while E = follow engine)" : ""); break;
      case 'o': oil = (oil >= 0x80) ? 0x00 : (uint8_t)(oil + 0x20); Serial.printf("oil test value %02X%s\n", oil, oilSrc.on ? " (ignored while :oil follows GMLAN; :oil off)" : ""); break;
      case 'h': highBeam = !highBeam; sendHighBeam(); break;
      case 'p':
        powerIdx = (powerIdx + 1) % POWER_MODE_COUNT;
        Serial.printf("power mode -> %s\n", POWER_MODES[powerIdx].name);
        sendPowerMode(true);
        break;
      case 'w':
        warnOff = !warnOff;
        if (warnOff) {                     // the lamp test cleared these after an ON then OFF, so do the same once
          for (uint8_t c : WARN_OFF_CODES) { const uint8_t f[] = {0x8A, 0xEA, 0x40, 0xA0, c, 0x00}; send(f); }
          delay(500);
          for (uint8_t c : WARN_OFF_CODES) { const uint8_t f[] = {0x8A, 0xEA, 0x40, 0x20, c, 0x00}; send(f); }
        }
        Serial.printf("warning-lamp-off messages %s\n", warnOff ? "ON (airbag 94, ABS 95/EE, tire AE, security C7, column lock DD)" : "OFF");
        break;
      case 'x':
        if (extraLampsOn < EXTRA_LAMP_COUNT) {
          extraLampsOn++;
          Serial.printf("lamp-off now also sent for code %02X (list:", EXTRA_LAMPS[extraLampsOn - 1]);
          for (uint8_t i = 0; i < extraLampsOn; i++) Serial.printf(" %02X", EXTRA_LAMPS[i]);
          Serial.println(") - which light went out?");
        } else {
          extraLampsOn = 0;
          Serial.println("extra lamp-off list cleared");
        }
        break;
      case 'y':
        if (srcSweep) { srcSweep = false; Serial.printf("SOURCE SWEEP stopped at 0x%02X\n", sweepSrc); }
        else {
          srcSweep = true; sweepSrc = 0; sweepStepAt = millis();
          Serial.println("SOURCE SWEEP: lamp-off for A6 81 82 85 from each source 00-FF, 2 s each (~9 min)");
          Serial.println("SRC 0x00");
        }
        break;
      case 'i': requestClusterVin(); break;
      case 'z':
        if (lampSweep) { lampSweep = false; sendLampCode(lampSweepCode, false); Serial.printf("LAMP SWEEP stopped at %02X\n", lampSweepCode); }
        else { lampManual = false; lampSweep = true; lampSweepCode = LAMP_SWEEP_FIRST; Serial.println("LAMP SWEEP 00-FF, 3 s per code (~13 min). Note the code shown when a light comes on."); lampSweepShow(); }
        break;
      case '.': lampStepManual(+1); break;
      case ',': lampStepManual(-1); break;
      case '0':
        if (lampManual || lampSweep) { sendLampCode(lampSweepCode, false); Serial.printf("lamp code %02X off, lamp test stopped\n", lampSweepCode); }
        lampManual = false; lampSweep = false;
        break;
      case 'W':
        if (clearPair >= 0) { clearPair = -1; Serial.println("CLEAR: sequence stopped"); }
        else clearSeqStart();
        break;
      case 'L':
        class2Listen = !class2Listen;
        if (class2Listen) Serial.println("CLASS 2 LISTEN-ONLY: the Teensy sends nothing on Class 2; every frame is printed. Press L again to resume.");
        else Serial.println("Class 2 transmit resumed");
        break;
      case 'C': {                            // clear the cluster's stored trouble codes (mode $04)
        const uint8_t clr[] = {0x6C, 0x60, 0xF1, 0x04};
        send(clr);
        Serial.println("sent 'clear trouble codes' to the cluster (6C 60 F1 04) - watch for the reply");
        break;
      }
      case 'E': coolantFromEngine = !coolantFromEngine;
        Serial.printf("coolant gauge %s\n", coolantFromEngine ? "follows the engine (GMLAN 0x510)" : "uses the 'c' test value");
        break;
      case 'e': engineView = !engineView; Serial.printf("engine readout %s\n", engineView ? "ON" : "OFF"); break;
      case 'Z':
        if (blockIdx >= 0) lampSweepBlink = blockBlink;     // toggle what the block test shows
        lampSweepBlink = lampSweepBlink ? 0x00 : 0x50;
        blockBlink = lampSweepBlink;
        Serial.printf("lamp tests now %s\n", lampSweepBlink ? "BLINK (50)" : "STEADY (00)");
        if (blockIdx >= 0) { blockSend(blockIdx, true); blockShow(); }
        break;
      case 'B':
        if (blockIdx >= 0) blockGo(-1);
        else {
          blockMode = 0; buildBlockList();
          lampManual = false; lampSweep = false;
          Serial.printf("BLOCK test: %u unknown codes in %u blocks of %u (confirmed codes skipped)\n",
                        blockCodeCount, blockCount(), BLOCK_SIZE);
          blockGo(0);
        }
        break;
      case 'T':
        if (blockIdx >= 0) blockGo(-1);
        else {
          blockMode = 1; buildBlockList();
          lampManual = false; lampSweep = false;
          Serial.printf("ID BLOCK test: %u display secondary IDs in %u blocks of %u\n", blockCodeCount, blockCount(), BLOCK_SIZE);
          blockGo(0);
        }
        break;
      case 'U':
        if (blockIdx >= 0) blockGo(-1);
        else {
          blockMode = 2; buildBlockList();
          lampManual = false; lampSweep = false;
          Serial.printf("ADDRESS BLOCK test: %u functional addresses in %u blocks of 8 (4 turn patterns each)\n", blockCodeCount, blockCount());
          blockGo(0);
        }
        break;
      case ']': if (blockIdx >= 0) blockGo(blockIdx + 1); break;
      case '[': if (blockIdx >= 0) blockGo(blockIdx > 0 ? blockIdx - 1 : 0); break;
      case 'V':
        fa30Variant = (fa30Variant + 1) % FA30_VARIANTS;
        Serial.printf("FA 30 reply variant %u: %s\n", fa30Variant, fa30Name(fa30Variant));
        break;
      case 'v': vinReplies = !vinReplies; Serial.printf("VIN replies %s (VIN %s%s)\n", vinReplies ? "ON" : "OFF", vin, vinFromCluster ? ", from cluster" : ", placeholder"); break;
      case 'g': gmlanLog = !gmlanLog; Serial.printf("GMLAN log %s\n", gmlanLog ? "ON" : "OFF"); break;
      case 'u':
        gmlanListenOnly = !gmlanListenOnly;
        gmlanBegin();
        if (gmlanListenOnly && obdPoll) { obdPoll = false; Serial.println("OBD requests OFF (listen-only can't send them) - :pid on restarts"); }
        Serial.printf("GMLAN now %s\n", gmlanListenOnly ? "LISTEN-ONLY (no ACK)" : "NORMAL (ACKs frames, sends nothing)");
        break;
      case 'k': keepAlive = !keepAlive; Serial.printf("keep-alive %s\n", keepAlive ? "ON" : "OFF"); break;
      case 'r': monitor = !monitor; Serial.printf("frame monitor %s (frames we sent are hidden)\n", monitor ? "ON" : "OFF"); break;
      case 'a':
        if (scanning) { scanning = false; sendDeviceControl(scanId - 1, 0x00); Serial.println("SCAN stopped"); }
        else { scanning = true; scanId = 0; memset(scanResult, 0, sizeof(scanResult)); scanStep(); }
        break;
      case 'n': if (scanning) scanStep(); break;
      case 'd': rawLogLeft = 200; Serial.println("raw log: next 200 reads (status data)"); break;
      case '?': help(); break;
      default: break;
    }
  }
}
