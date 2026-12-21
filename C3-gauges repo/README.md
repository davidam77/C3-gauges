# C3-gauges
Code and circuit design for a controller to drive C6 Corvette gauges in a C3 Corvette with an engine from a 2005 GTO.

The project is a 1980 C3 Corvette restomod with the LS2 / T56 from a 2005 Pontiac GTO.
A 2005 C6 Corvette instrument cluster is driven by a Teensy 4.1: engine data comes from
the GTO's high-speed GMLAN (CAN), and the cluster is fed over GM Class 2 (SAE J1850 VPW)
through an XC68HC58 Class 2 module. A CrowPanel 1.28" rotary display handles climate,
DIC, headlight, wiper and exhaust controls over a serial link to the Teensy.

## Repository layout
```
firmware/Teensy_Cluster/       production cluster firmware (v1.0)
firmware/Teensy_ClusterTest/   bench test sketch used to find the messages (v3.12)
docs/                          C6 cluster Class 2 and GTO GMLAN message reference
display/                       CrowPanel display firmware, Teensy link test, C3Link library
```

## Status
| Cluster function | Source | Status |
|---|---|---|
| Tachometer | wired engine-speed signal | working |
| Coolant temperature | GMLAN 0x510 | working |
| Oil pressure | GMLAN 0x348 | working |
| Voltage | ECM OBD PID 42 (fallback: Teensy pin 20 divider) | working |
| Fuel level | ECM OBD PID 2F, last level kept in EEPROM | working |
| Warning lamps / DIC messages cleared at start-up | Class 2 | working |
| Turn-signal indicators | Class 2 (BCM message not yet identified) | open |
| High-beam indicator | Class 2 `8A EA 10 A0/20 91 00` | message known, not wired yet |

## Hardware (bench)
| Function | Teensy 4.1 pins |
|---|---|
| XC68HC58 Class 2 module (via TXS0108E level shifter) | CS 10, MOSI 11, MISO 12, SCK 13, INT 9, RST 30 |
| GMLAN (Waveshare SN65HVD230, CAN1, 500 kbps) | TX 22, RX 23 - OBD-II pin 6 CAN-H, pin 14 CAN-L, pin 5 GND |
| Battery voltage (10k / 2.2k divider, 0.1 uF) | pin 20 (A6) |
| CrowPanel display link (Serial2) | TX 8, RX 7 |

## Building
- Teensy sketches: Arduino IDE with Teensyduino, Board = Teensy 4.1. Libraries: FlexCAN_T4 (included with Teensyduino), SPI, EEPROM.
- Display: see [display/README.md](display/README.md).

## Notes
The Class 2 messages were found by testing on the bench and in the GTO, and from
public captures of other GM vehicles; they are not from GM documentation. Use at your own risk.
