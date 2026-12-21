// Teensy_Cluster.ino - production firmware: runs the 2005 C6 Corvette instrument
// cluster over Class 2 from the LS2's GMLAN data. Built from Teensy_ClusterTest
// v3.12 with every test feature removed; only behaviour confirmed on the bench
// and in the GTO (2026-12-18 to 2026-12-20) is kept.
// Reference: "Class 2 Module/C6 cluster Class 2 reference.md".
//
// What it does
//   Class 2 (XC68HC58 module on SPI):
//     - power mode RUN every 2 s and keep-alives every 250 ms (wake the cluster)
//     - gauges every 500 ms: coolant, oil pressure, fuel, voltage
//     - warning lamps off every second (airbag, ABS, security, tire monitor,
//       column lock), plus the one-time DIC-message clear 4 s after start
//     - answers the cluster's VIN requests
//   GMLAN (CAN1, 500 kbps, normal mode):
//     - coolant 0x510 byte 1 (deg C + 40, sent to the cluster unchanged)
//     - oil 0x348 bytes 4-5 in kPa, / 4 for the cluster
//     - asks the ECM for OBD PID 42 (voltage) and PID 2F (fuel), once a second each
//   Voltage: ECM PID 42 -> pin 20 divider (if wired) -> fixed 14.40 V.
//   Fuel: ECM PID 2F; the last level is saved in EEPROM and shown at power-up.
//   Not included yet: turn-signal and high-beam indicators (messages not found).
//
// Pins: Class 2 module CS 10, RST 30, SCK 13 / MOSI 11 / MISO 12 (TXS0108E);
//       GMLAN Waveshare SN65HVD230 TX 22 / RX 23; battery divider on pin 20 (A6).
// Serial 115200, optional (nothing waits for it):  status   vcal <volts>   vcal reset

#define FW_VERSION "1.0"
#define FW_DATE    "2026-12-20"

#include <SPI.h>
#include <FlexCAN_T4.h>
#include <EEPROM.h>

// ------------------------------------------------------------ settings
const uint8_t  PIN_CS = 10, PIN_RST = 30, PIN_VBAT = 20;
const uint32_t RESET_LOW_MS      = 20;     // test sketch held reset 1000 ms; retried at 1000 ms if config fails
const uint32_t BYTE_GAP_US       = 1000;   // SPI gap per byte when sending (proven value from the examples)
const uint32_t KEEPALIVE_MS      = 250;
const uint32_t GAUGE_MS          = 500;
const uint32_t WARN_OFF_MS       = 1000;
const uint32_t POWER_MODE_MS     = 2000;
const uint32_t OBD_REQUEST_MS    = 500;    // alternates PID 42 / 2F, so each once a second
const uint32_t OBD_FRESH_MS      = 3000;   // ECM reply older than this = not answering
const uint32_t CLEAR_START_MS    = 4000;   // DIC clear: AC on at 4 s ...
const uint32_t CLEAR_HOLD_MS     = 4000;   // ... held 4 s, then off
const uint32_t FUEL_SAVE_MS      = 60000;
const float    VBAT_DIVIDER      = (10.0f + 2.2f) / 2.2f;
const float    VBAT_MIN_VALID    = 6.0f;   // below this the divider isn't wired
const int      EEPROM_VCAL_ADDR  = 0;      // float (same layout as the test sketch)
const int      EEPROM_FUEL_ADDR  = 4;      // byte 4 = fuel raw, byte 5 = 0xA5 when valid

// VIN sent when the cluster asks (placeholder in 2005 Corvette format).
const char VIN[18] = "1G1YY24U155100001";

// XC68HC58 2-byte SPI exchange: [data] [command]
const uint8_t CMD_CONFIG = 0x18, CMD_FIRST = 0x14, CMD_MIDDLE = 0x04, CMD_LAST = 0x0C, CMD_READ = 0x02;
SPISettings j1850Spi(100000, MSBFIRST, SPI_MODE3);

FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> gmlan;

// ------------------------------------------------------------ state
volatile uint8_t txResult = 0xFF;          // completion code of our last frame (30 ok, 60 cut short)
uint32_t txFailures = 0;
uint8_t  coolantRaw = 0;    bool coolantSeen = false;  uint32_t coolantAt = 0;
uint16_t oilKpa = 0;        bool oilSeen = false;
uint16_t ecmMilliVolts = 0; uint32_t ecmVoltAt = 0;
uint8_t  fuelRaw = 0;       bool fuelKnown = false;    uint32_t fuelAt = 0;
uint8_t  fuelSaved = 0;     bool fuelSavedValid = false;
float    vbatCal = 1.0f, vbatVolts = 0;
uint32_t bootMs = 0;
uint8_t  clearState = 0;                   // 0 waiting, 1 AC held on, 2 done
uint32_t clearAt = 0;

bool fresh(uint32_t at) { return at && millis() - at < OBD_FRESH_MS; }

// ------------------------------------------------------------ Class 2 module
uint8_t xfer(uint8_t data, uint8_t cmd, uint32_t gapUs, uint8_t *status = nullptr) {
  SPI.beginTransaction(j1850Spi);
  digitalWrite(PIN_CS, LOW);
  delayMicroseconds(gapUs);
  uint8_t s = SPI.transfer(data);
  uint8_t r = SPI.transfer(cmd);
  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();
  delayMicroseconds(gapUs);
  if (status) *status = s;
  return r;
}

bool resetModule(uint32_t lowMs) {
  digitalWrite(PIN_RST, LOW);
  delay(lowMs);
  digitalWrite(PIN_RST, HIGH);
  delay(50);
  uint8_t st;
  xfer(0x12, CMD_CONFIG, BYTE_GAP_US, &st);
  return st == 0x10;                       // 10 = configured and empty
}

void sendFrame(const uint8_t *b, uint8_t n);
void handleFrame(const uint8_t *f, uint8_t n);

// Read the module's receive buffer. Status 10 = empty; top two bits set = end of
// frame, and the data byte is then a completion code (30/60 = our frame, 00 = another node).
void pollClass2() {
  static uint8_t buf[16], len = 0;
  static bool busy = false;                // a VIN reply sends from inside here
  if (busy) return;
  busy = true;
  for (uint8_t i = 0; i < 32; i++) {
    uint8_t st, d = xfer(0x00, CMD_READ, 100, &st);
    if (st == 0x10 || st == 0x00 || st == 0xFF) break;
    if ((st & 0xC0) != 0xC0) { if (len < sizeof(buf)) buf[len++] = d; continue; }
    if (d == 0x30 || d == 0x60) txResult = d;
    else handleFrame(buf, len);
    len = 0;
  }
  busy = false;
}

void pollGmlan() { gmlan.events(); }

// Send one frame (no CRC, the module adds it); wait for its echo, retry if cut short.
void sendFrame(const uint8_t *b, uint8_t n) {
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    txResult = 0xFF;
    xfer(b[0], CMD_FIRST, BYTE_GAP_US);
    for (uint8_t i = 1; i + 1 < n; i++) xfer(b[i], CMD_MIDDLE, BYTE_GAP_US);
    xfer(b[n - 1], CMD_LAST, BYTE_GAP_US);
    uint32_t t0 = millis();
    while (txResult == 0xFF && millis() - t0 < 40) { pollClass2(); pollGmlan(); }
    if (txResult != 0x60) return;
  }
  txFailures++;
}
template <size_t N> void send(const uint8_t (&b)[N]) { sendFrame(b, N); }

// The cluster asks for the VIN: physical "6C 10 <src> 3C <blk>" or functional "xx FA <src> <1-5>".
void handleFrame(const uint8_t *f, uint8_t n) {
  if (n >= 5 && f[1] == 0x10 && f[3] == 0x3C) {
    uint8_t blk = f[4], r[12] = {0x6C, f[2], 0x10, 0x7C, blk}, len = 5;
    if (blk == 1)      { r[len++] = 0x00; for (int i = 0; i < 5; i++) r[len++] = VIN[i]; }
    else if (blk == 2) { for (int i = 5; i < 11; i++)  r[len++] = VIN[i]; }
    else if (blk == 3) { for (int i = 11; i < 17; i++) r[len++] = VIN[i]; }
    else return;
    sendFrame(r, len);
  } else if (n >= 4 && f[1] == 0xFA && f[3] >= 1 && f[3] <= 5) {
    uint8_t sa = f[3], r[8] = {0x88, 0xFB, 0x40, sa, 0, 0, 0, 0};
    if (sa == 1) r[7] = VIN[0];
    else memcpy(r + 4, VIN + 1 + 4 * (sa - 2), 4);
    sendFrame(r, 8);
  }
}

// ------------------------------------------------------------ cluster messages
void sendPowerMode() { const uint8_t f[] = {0x28, 0xFF, 0x40, 0x06, 0x07, 0x0B, 0x0B}; send(f); }   // RUN

void sendKeepAlive() {
  const uint8_t pcm[] = {0xE8, 0xFF, 0x10, 0x03}, bcm[] = {0xE8, 0xFF, 0x40, 0x03};
  send(pcm); send(bcm);
}

void sendLamp(uint8_t code, bool on) {
  const uint8_t f[] = {0x8A, 0xEA, 0x40, (uint8_t)(on ? 0xA0 : 0x20), code, 0x00};
  send(f);
}

void sendWarningsOff() {
  const uint8_t airbag[]   = {0x8A, 0xEA, 0x58, 0x20, 0x94, 0x00};
  const uint8_t abs_[]     = {0x8A, 0xEA, 0x28, 0x20, 0x95, 0x00};
  const uint8_t security[] = {0x6A, 0xEA, 0x40, 0x20, 0x9E, 0x00};   // must be priority 6A
  send(airbag); send(abs_); send(security);
  if (clearState == 1) return;             // don't fight the DIC clear while AC is held on
  static const uint8_t CODES[] = {0xAE, 0xC7, 0xDD, 0xEE};        // tire monitor, security, column lock, ABS 2
  for (uint8_t c : CODES) sendLamp(c, false);
}

// One-time DIC clear: lamp code AC on for 4 s, then off (clears "Service Tire
// Monitor", "Service Vehicle Soon", "Service Column Lock").
void runDicClear(uint32_t now) {
  static uint32_t lastHold = 0;
  if (clearState == 0 && now - bootMs >= CLEAR_START_MS) { clearState = 1; clearAt = now; lastHold = 0; }
  if (clearState != 1) return;
  if (now - lastHold >= 1000) { lastHold = now; sendLamp(0xAC, true); }
  if (now - clearAt >= CLEAR_HOLD_MS) { sendLamp(0xAC, false); clearState = 2; }
}

uint16_t voltCentivolts() {
  if (fresh(ecmVoltAt)) return (uint16_t)min((ecmMilliVolts + 5) / 10, 2000);
  if (vbatVolts >= VBAT_MIN_VALID) return (uint16_t)min((int)(vbatVolts * 100.0f + 0.5f), 2000);
  return 1440;
}

void sendGauges() {
  uint16_t cv = voltCentivolts();
  const uint8_t volts[] = {0x88, 0x73, 0x40, 0x08, (uint8_t)(cv >> 8), (uint8_t)cv};
  const uint8_t fuel[]  = {0xA8, 0x83, 0x10, 0x12, fuelKnown ? fuelRaw : (uint8_t)0};
  const uint8_t cool[]  = {0x68, 0x49, 0x10, 0x10, coolantSeen ? coolantRaw : (uint8_t)0};
  const uint8_t oil[]   = {0xA8, 0x4B, 0x10, 0x11, (uint8_t)min(oilKpa / 4, 255)};
  send(volts); send(fuel); send(cool); send(oil);
}

// ------------------------------------------------------------ GMLAN
void gmFrame(const CAN_message_t &m) {
  switch (m.id) {
    case 0x510: if (m.len >= 2) { coolantRaw = m.buf[1]; coolantSeen = true; coolantAt = millis(); } break;
    case 0x348: if (m.len >= 6) { oilKpa = (m.buf[4] << 8) | m.buf[5]; oilSeen = true; } break;
    case 0x7E8:                                                // OBD mode 1 reply "<len> 41 <pid> A [B]"
      if (m.len >= 4 && m.buf[1] == 0x41) {
        if (m.buf[2] == 0x42 && m.buf[0] >= 4) { ecmMilliVolts = (m.buf[3] << 8) | m.buf[4]; ecmVoltAt = millis(); }
        if (m.buf[2] == 0x2F && m.buf[0] >= 3) { fuelRaw = m.buf[3]; fuelKnown = true; fuelAt = millis(); }
      }
      break;
  }
}

void gmlanBegin() {
  gmlan.begin();
  gmlan.setBaudRate(500000);               // normal mode: the OBD requests need to transmit
  gmlan.enableFIFO();
  gmlan.enableFIFOInterrupt();
  gmlan.setFIFOFilter(REJECT_ALL);         // hardware filter: only the three IDs used
  gmlan.setFIFOFilter(0, 0x510, STD);
  gmlan.setFIFOFilter(1, 0x348, STD);
  gmlan.setFIFOFilter(2, 0x7E8, STD);
  gmlan.onReceive(gmFrame);
}

void obdRequest(uint8_t pid) {
  CAN_message_t m;
  m.id = 0x7DF; m.len = 8;
  const uint8_t d[8] = {0x02, 0x01, pid, 0, 0, 0, 0, 0};
  memcpy(m.buf, d, 8);
  gmlan.write(m);
}

// ------------------------------------------------------------ battery / fuel storage
void readVbat() {
  uint32_t sum = 0;
  for (int i = 0; i < 4; i++) sum += analogRead(PIN_VBAT);
  float v = (sum / 4.0f) * 3.3f / 4095.0f * VBAT_DIVIDER * vbatCal;
  vbatVolts = (vbatVolts < 1.0f) ? v : vbatVolts * 0.8f + v * 0.2f;
}

// Saved at most once a minute, key on (ECM >= 10 V), and only after a change of 2+ counts.
void saveFuel() {
  if (!fresh(fuelAt) || !fresh(ecmVoltAt) || ecmMilliVolts < 10000) return;
  if (fuelSavedValid && abs((int)fuelRaw - (int)fuelSaved) < 2) return;
  fuelSaved = fuelRaw; fuelSavedValid = true;
  EEPROM.put(EEPROM_FUEL_ADDR, fuelSaved);
  EEPROM.put(EEPROM_FUEL_ADDR + 1, (uint8_t)0xA5);
}

// ------------------------------------------------------------ serial (optional)
void printStatus() {
  Serial.printf("Teensy_Cluster v%s  up %lu s  TX failures %lu\n", FW_VERSION, (unsigned long)(millis() / 1000), (unsigned long)txFailures);
  Serial.printf("  coolant %s", coolantSeen ? "" : "no data");
  if (coolantSeen) Serial.printf("%d C%s", (int)coolantRaw - 40, millis() - coolantAt > 3000 ? " (stale)" : "");
  Serial.printf("   oil %u kPa%s\n", oilKpa, oilSeen ? "" : " (no data)");
  Serial.printf("  voltage %u.%02u V from %s   pin 20 %.2f V (cal %.4f)\n", voltCentivolts() / 100, voltCentivolts() % 100,
                fresh(ecmVoltAt) ? "ECM" : vbatVolts >= VBAT_MIN_VALID ? "pin 20" : "fixed", vbatVolts, vbatCal);
  Serial.printf("  fuel %u%% (raw %u)%s\n", (fuelRaw * 100 + 127) / 255, fuelRaw, fresh(fuelAt) ? "" : fuelKnown ? " saved/stale" : " no data");
}

void serialCommands() {
  static char line[32]; static uint8_t n = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { if (n < sizeof(line) - 1) line[n++] = c; continue; }
    line[n] = 0; n = 0;
    char *cmd = strtok(line[0] == ':' ? line + 1 : line, " ");
    if (!cmd) continue;
    if (!strcmp(cmd, "status")) printStatus();
    else if (!strcmp(cmd, "vcal")) {
      char *a = strtok(nullptr, " ");
      if (a && !strcmp(a, "reset")) vbatCal = 1.0f;
      else if (a && vbatVolts >= VBAT_MIN_VALID && atof(a) >= 6 && atof(a) <= 18) { vbatCal *= atof(a) / vbatVolts; vbatVolts = atof(a); }
      else { Serial.println("vcal <multimeter volts> (needs the pin 20 divider wired)   vcal reset"); continue; }
      EEPROM.put(EEPROM_VCAL_ADDR, vbatCal);
      Serial.printf("battery calibration %.4f saved\n", vbatCal);
    } else Serial.println("commands: status   vcal <volts>   vcal reset");
  }
}

// ------------------------------------------------------------ setup / loop
void setup() {
  bootMs = millis();
  Serial.begin(115200);                    // never waited on
  pinMode(PIN_CS, OUTPUT);  digitalWrite(PIN_CS, HIGH);
  pinMode(PIN_RST, OUTPUT);
  pinMode(PIN_VBAT, INPUT_PULLDOWN);
  analogReadResolution(12);

  EEPROM.get(EEPROM_VCAL_ADDR, vbatCal);
  if (!(vbatCal > 0.8f && vbatCal < 1.2f)) vbatCal = 1.0f;
  uint8_t mark = 0;
  EEPROM.get(EEPROM_FUEL_ADDR, fuelSaved);
  EEPROM.get(EEPROM_FUEL_ADDR + 1, mark);
  if (mark == 0xA5) { fuelRaw = fuelSaved; fuelKnown = fuelSavedValid = true; }

  SPI.begin();
  gmlanBegin();                            // receiving starts while the module resets
  bool ok = resetModule(RESET_LOW_MS);
  if (!ok) ok = resetModule(1000);         // fall back to the proven reset timing
  readVbat();

  sendPowerMode();                         // wake the cluster straight away
  sendKeepAlive();
  sendGauges();

  Serial.printf("Teensy_Cluster v%s (%s)  Class 2 module %s  boot %lu ms\n", FW_VERSION, FW_DATE,
                ok ? "OK" : "NOT RESPONDING", (unsigned long)(millis() - bootMs));
  if (CrashReport) Serial.print(CrashReport);
}

void loop() {
  static uint32_t tKeep = 0, tGauge = 0, tWarn = 0, tPower = 0, tObd = 0, tFuel = 0, tVbat = 0, tRx = 0;
  static bool obdFuelTurn = false;
  uint32_t now = millis();

  pollGmlan();
  if (now - tRx >= 5)              { tRx = now;    pollClass2(); }
  if (now - tKeep >= KEEPALIVE_MS) { tKeep = now;  sendKeepAlive(); }
  if (now - tGauge >= GAUGE_MS)    { tGauge = now; sendGauges(); }
  if (now - tWarn >= WARN_OFF_MS)  { tWarn = now;  sendWarningsOff(); }
  if (now - tPower >= POWER_MODE_MS) { tPower = now; sendPowerMode(); }
  runDicClear(now);
  if (now - tObd >= OBD_REQUEST_MS) { tObd = now; obdRequest(obdFuelTurn ? 0x2F : 0x42); obdFuelTurn = !obdFuelTurn; }
  if (now - tVbat >= 100)          { tVbat = now;  readVbat(); }
  if (now - tFuel >= FUEL_SAVE_MS) { tFuel = now;  saveFuel(); }
  serialCommands();
}
