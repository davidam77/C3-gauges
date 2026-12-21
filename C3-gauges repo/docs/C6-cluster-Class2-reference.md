# C6 (2005) cluster – Class 2 and GTO GMLAN reference

Found on the bench and in the 2005 GTO, 2026-12-18 to 2026-12-19.
Lamp/message results are from David's manual lamp test (sketch v1.9).

## Class 2 messages the cluster accepts

| Message | Bytes | Notes |
|---|---|---|
| Power mode (from BCM, every 2 s) | `28 FF 40 06 <mode> <key> 0B` | OFF 01 00, ACC 06 09, RUN 07 0B, CRANK 08 03. Wakes the cluster. |
| Keep-alive | `E8 FF 10 03`, `E8 FF 40 03` | every 250 ms |
| Voltage | `88 73 40 08 hi lo` | 16-bit, 0.01 V per count (05 A0 = 14.40 V). Not broadcast on GTO GMLAN. Confirmed source (v3.9): Teensy asks the ECM for OBD PID 42 (`7DF 02 01 42`, reply `7E8 04 41 42 hi lo`, mV) – reads 0 V key off, 12.0 V key on. Pin 20 divider is the fallback |
| Fuel | `A8 83 10 12 xx` | 00–FF, 00 = empty. Confirmed (v3.9): ECM OBD PID 2F raw byte (`7E8 03 41 2F A`, % = A×100/255) passes straight through – 20% (raw 50) read correctly |
| Coolant | `68 49 10 10 xx` | °C + 40 – fed straight from GTO 0x510 byte 1, gauge confirmed correct |
| Oil pressure | `A8 4B 10 11 xx` | 4 kPa per count (0x60 = 96 → ~55 psi). Fed from GTO 0x348 bytes 4-5 ÷ 4 – confirmed 2026-12-20 |
| High beam | `8A EA 10 A0/20 91 00` | on / off |
| Lamp / DIC message | `8A EA <src> A0/20 <code> 00` | A0 = on, 20 = off. Source 40 (BCM) works for all codes below. |
| Cluster lamp status (sent by the cluster) | `xx EB 60 20/22 <code>` | 20 = off, 22 = on/fault |

Tachometer: driven by the wired engine-speed signal, not Class 2.

## Lamp / DIC codes (`8A EA 40 A0 <code> 00` = on)

| Code | Shows |
|---|---|
| 81 | "Change Engine Oil" |
| 83 | Low oil pressure |
| 84 | "Check Oil Level" |
| 85 | "Engine Overheated Stop Engine" |
| 88 | Skip-shift lamp |
| 89 | "Upshift Now" |
| 8C / 8D | "Cruise Disengaged" appeared on the 8D step (from 8C or 8D) |
| 90 | Seat belt lamp |
| 94 | Airbag lamp |
| 95 | ABS lamp |
| 96 | "ABS Active" |
| 9A | "Traction System Active" |
| 9C | "Check Coolant Level" |
| 9D | "Coolant Over Temp" |
| A3 | "Top Not Secure" |
| AD | "Service Ride Control" |
| AE | Tire monitor |
| B3 | "Battery Saver Active" |
| B4 | "Hot Engine A/C Off" |
| B7 | "Reduce Engine Power" |
| B9 | "Service A/C" |
| BA | "Service Electrical System" |
| C2 | "Active Handling" |
| C7 | Security lamp |
| CB | "Transmission Hot Idle Engine" |
| CC | "Check Gas Cap" |
| CE | "Headlamps Suggested" |
| D5 | "Max Speed" |
| D6 | "Service Transmission" |
| DD | "Service Column Lock" |
| E9 | "Engine Protection Reduce Engine RPM" |
| EE | ABS lamp (second code) |
| FA | "FOB Battery Low" |

No visible change: 80, 82, 86, 87, 8A, 8B, 8E, 8F, 91–93, 97–99, 9B, 9E–A2, A4–AC, AF–B2, B5, B6, B8, BB–C1, C3–C6, C9, CA, CD, CF–D4, D7–DC, DE–E8, EA–ED, EF–FF.
Turn signals: the 2006 wiring diagram shows they come from the BCM over Class 2. Not found as a lamp code (all 221 unknown codes 00–FF tried, steady and blink, 2026-12-20) nor as any other display secondary ID (`8A EA 40 <id> FF FF`, all 254 IDs). So they use a different functional address than EA. Also not found with the J2178-4 exterior-lamp patterns (`8A <addr> 40 A4/24 01 FF`, `A1/21 07 FF`) at all 246 safe functional addresses (sketch v3.8). Next step: record a real C6 (OBDLink LX, `ATSP2` + `STMA`, or the Teensy in `L` mode) while working the signals.

### Startup "all clear" (sketch v2.8, confirmed 2026-12-20)
1. Once, ~4 s after wake-up: `8A EA 40 A0 AC 00` (AC on), hold ~4 s (repeat every 1 s), then `8A EA 40 20 AC 00`.
   This clears all the DIC messages ("Service Tire Monitor", "Service Vehicle Soon", "Service Column Lock") and they stay cleared.
2. Every second: `8A EA 58 20 94 00` (airbag lamp off), `8A EA 28 20 95 00` (ABS lamp off),
   and from source 40 lamp-off for AE, C7, DD, EE.

Turning DD on (or stepping DB→DE) makes "Service Column Lock" flash – avoid.

3. Every second: `6A EA 40 20 9E 00` – **security lamp off** (confirmed 2026-12-20, sketch v3.7). Must be priority **6A**: the same frame at 8A did nothing. Frame from a GM truck capture on GMTNation, where the BCM sends it repeatedly at key-on and the cluster answers `AA EB 60 20 9E 00`.

All warnings now clear at startup.

## Requests the cluster sends at wake-up

| Request | Meaning | Reply |
|---|---|---|
| `C9 FA 60 03` | VIN part 3 (functional) | `88 FB 40 03 <VIN chars 5-8>` – asked once, appears accepted |
| `C9 FA 60 30` | Unknown, repeats ~1/s for ~12 s | No reply found yet (`V` variants) |

## GTO high-speed GMLAN (OBD pins 6/14, 500 kbps)

| ID | Rate | Signal |
|---|---|---|
| 0x110 | 15 ms | rpm = (byte1 << 8 \| byte2) / 4 – confirmed against the tach |
| 0x510 | 500 ms | byte1 − 40 = coolant °C – confirmed; byte7 − 40 slowly changing (intake air temp?) |
| 0x348 | 250 ms | bytes 4-5 (16-bit) = oil pressure in kPa – confirmed (0 off, ~20 psi warm idle, 0 at shutdown); byte 2 = 40 when engine running |
| 0x110 | 15 ms | byte 5 × 2 = MAP kPa (likely: ~98 engine off, drops at idle, spikes on blips) |
| 0x300 | 125 ms | byte 3 − 40 = slowly rising temperature (oil or transmission?) |
| 0x670 / 0x671 | 2.8 s | VIN in ASCII, characters reversed |
| 0x120, 0x124 | 15 ms | two near-identical 16-bit pairs – likely throttle / pedal position (redundant sensors) |
| 0x140, 0x380 | 25–40 ms | contain rolling counter + checksum |
