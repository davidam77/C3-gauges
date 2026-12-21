# C3 Display Link — Teensy 4.1 ↔ CrowPanel 1.28" rotary

```
libraries/C3Link/          shared library: message structs + framed CRC transport (used by BOTH boards)
Teensy_DisplayLink/        Teensy 4.1 bench sketch (Serial2)
C3_Display/                CrowPanel firmware: menus + link (Serial1, GPIO43/44)
lv_conf.h                  LVGL configuration (copy next to the lvgl library)
C3_Display_screens.png     screen layouts
```

## Install
1. Copy `libraries/C3Link` into your Arduino libraries folder
   (e.g. `Documents\Arduino\libraries\C3Link`). Both sketches `#include <C3Link.h>`,
   so there is only ONE copy of the message definitions.
2. **CrowPanel (C3_Display):** libraries lvgl, LovyanGFX, Adafruit NeoPixel; put `lv_conf.h`
   beside the lvgl library folder. Board settings: ESP32S3 Dev Module, PSRAM = OPI,
   **USB CDC On Boot = Enabled**.
3. **Teensy:** Board = Teensy 4.1, USB Type = Serial.

## Wiring (bench)
| Teensy 4.1 | CrowPanel UART port |
|---|---|
| pin 8 (Serial2 TX) | RX — GPIO44 |
| pin 7 (Serial2 RX) | TX — GPIO43 |
| GND | GND |

Power the CrowPanel from USB on the bench. Both sides are 3.3 V, so no level shifter.
Confirm the pin order on the CrowPanel's 4-pin UART connector with a meter before wiring.

## Protocol
Frame: `A5 | LEN | TYPE | SEQ | FLAGS | payload | CRC16-CCITT (lo,hi)`, 115200 8N1.

| Msg | Dir | Delivery | Rate |
|---|---|---|---|
| `DISPLAY_STATE` (HVAC, wipers, exhaust, brightness) | display → Teensy | best effort, full state | 200 ms + on change |
| `DIC_BUTTON` | display → Teensy | acked, 4 retries, de-duplicated | on press |
| `VEHICLE_STATUS` (temps, RH, fuel, oil, volts, lamps, power, faults) | Teensy → display | best effort | 200 ms |

Link is "lost" after 1 s without a valid frame. The Teensy then falls back to climate
AUTO 72 °F with A/C, wipers at low if they were on (never turns them on), and exhaust unchanged.
`PROTOCOL_VERSION` is in every state frame: if you change a struct, bump it.

## Bench test
Teensy USB console: `h` headlights (display dims to 40 %), `r` RUN, `s` link stats.
CrowPanel LED 0: green = link up, red = link lost. Knob screens: Volume = blower
(AUTO / 1–4), Temperature = setpoint 60–85 °F, Brightness = screen.
Pull the TX wire and the Teensy should report `LOST -> fallback` within about 1 s.

## Protocol version
`PROTOCOL_VERSION` is 3. Reflash BOTH boards after changing the library - a board on another
version is ignored. v3 includes `switchFlags` (wiper rocker on, exhaust installed), `PWR_PHONE_KEY`,
`LAMP_DOORS_UP`, `headlightMode` in DisplayState, `SW_HEADLIGHT_ON` and `MSG_HEADLIGHT_WINK` (reliable).

## C3_Display menus
| Menu | Knob spin | Knob press | Tap | Swipe | Double tap |
|---|---|---|---|---|---|
| Top | scroll menus | open | - | - | - |
| Ignition (boot) | | | | | red = no phone key, green = key |
| Climate | AUTO: setpoint / MANUAL: fan 0-4 | A/C on/off | MANUAL: vent mode | AUTO <-> MANUAL | back |
| DIC | select Gas/Gauge/Trip/Option | Reset (2 s hold) | press selected | reserved | back |
| Headlights (switch on) | scroll LOW/HIGH/RUNNING/DOORS UP/WINK | select | select | scroll | back |
| Wipers (rocker on) | INT delay 1-10 | speed INT/SLOW/FAST | | speed | back |
| Exhaust (when installed) | | | Awesome / less Awesome | | back |

Last selections are saved to flash 3 s after a change.

Teensy bench keys: `h` headlight switch on/off (lamps follow the selected mode), `w` wiper rocker, `k` phone key,
`x` exhaust installed, `r` RUN, `s` stats.
