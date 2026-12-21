// C3Link.h — framed, CRC-checked serial link between the Teensy 4.1 body
// controller and the CrowPanel 1.28" rotary display (ESP32-S3).
//
// The same class runs on both ends. It only needs an Arduino Stream
// (Teensy Serial2 / ESP32 Serial1) and millis().
//
// Wire format (little-endian):
//
//   +------+-----+------+-----+-------+-----------------+---------+
//   | 0xA5 | LEN | TYPE | SEQ | FLAGS | PAYLOAD[LEN]    | CRC16   |
//   +------+-----+------+-----+-------+-----------------+---------+
//     SOF                                                  lo, hi
//
//   CRC16-CCITT (poly 0x1021, init 0xFFFF) over LEN..end of PAYLOAD.
//   FLAGS bit0 = ACK requested. An ACK is TYPE=MSG_ACK with the SEQ being acked.
//
// Two delivery classes:
//   send()          best effort. Use for state that is re-sent periodically
//                   (DisplayState, VehicleStatus) — a lost frame heals itself.
//   sendReliable()  queued, acked, retried. Use for one-shot events
//                   (DIC button presses) that must happen exactly once.

#pragma once
#include <Arduino.h>
#include "C3LinkMessages.h"

namespace c3link {

constexpr uint8_t  SOF             = 0xA5;
constexpr uint8_t  MAX_PAYLOAD     = 64;
constexpr uint8_t  HEADER_LEN      = 4;     // LEN, TYPE, SEQ, FLAGS
constexpr uint8_t  CRC_LEN         = 2;
constexpr uint8_t  MAX_FRAME       = 1 + HEADER_LEN + MAX_PAYLOAD + CRC_LEN;
constexpr uint8_t  FLAG_ACK_REQ    = 0x01;

constexpr uint32_t DEFAULT_BAUD    = 115200;
constexpr uint32_t STATE_PERIOD_MS = 200;   // how often each side sends its state
constexpr uint32_t LINK_TIMEOUT_MS = 1000;  // no valid frame for this long = link lost
constexpr uint32_t ACK_TIMEOUT_MS  = 60;    // wait this long before a retry
constexpr uint8_t  MAX_RETRIES     = 4;     // then the event is dropped
constexpr uint32_t BYTE_TIMEOUT_MS = 20;    // gap inside a frame = discard partial frame
constexpr uint32_t DEDUP_WINDOW_MS = 500;   // ignore a repeated reliable SEQ within this window
constexpr uint8_t  TX_QUEUE_LEN    = 4;     // pending reliable events

struct LinkStats {
  uint32_t rxFrames        = 0;
  uint32_t rxCrcErrors     = 0;
  uint32_t rxFramingErrors = 0;  // bad length or mid-frame timeout
  uint32_t rxDuplicates    = 0;  // retransmits we had already delivered
  uint32_t txFrames        = 0;
  uint32_t txRetries       = 0;
  uint32_t txDropped       = 0;  // reliable events never acked
  uint32_t txBusy          = 0;  // best-effort frames skipped: TX buffer full
};

// Called for every valid, non-ACK, non-duplicate frame.
using FrameHandler = void (*)(uint8_t type, const uint8_t *payload, uint8_t len, void *ctx);

class Link {
 public:
  void begin(Stream &port, FrameHandler handler, void *ctx = nullptr);

  // Call often (every loop pass). Reads all waiting bytes, dispatches frames,
  // runs ack timeouts / retries. Never blocks.
  void poll();

  bool send(uint8_t type, const void *payload, uint8_t len);
  bool sendReliable(uint8_t type, const void *payload, uint8_t len);

  template <typename T> bool send(uint8_t type, const T &msg) {
    static_assert(sizeof(T) <= MAX_PAYLOAD, "payload too large");
    return send(type, &msg, (uint8_t)sizeof(T));
  }
  template <typename T> bool sendReliable(uint8_t type, const T &msg) {
    static_assert(sizeof(T) <= MAX_PAYLOAD, "payload too large");
    return sendReliable(type, &msg, (uint8_t)sizeof(T));
  }

  // True when a valid frame arrived within LINK_TIMEOUT_MS.
  bool connected() const;
  uint32_t msSinceLastRx() const;
  uint8_t pendingReliable() const { return txCount_; }
  const LinkStats &stats() const { return stats_; }

  static uint16_t crc16(const uint8_t *data, size_t len, uint16_t crc = 0xFFFF);

 private:
  struct Pending {
    uint8_t  type;
    uint8_t  seq;
    uint8_t  len;
    uint8_t  tries;
    uint32_t lastSendMs;
    uint8_t  payload[MAX_PAYLOAD];
  };

  bool writeFrame(uint8_t type, uint8_t seq, uint8_t flags, const uint8_t *payload, uint8_t len);
  void sendAck(uint8_t seq);
  void handleByte(uint8_t b, uint32_t now);
  void handleFrame(uint32_t now);
  void serviceReliable(uint32_t now);

  Stream      *port_    = nullptr;
  FrameHandler handler_ = nullptr;
  void        *ctx_     = nullptr;

  // receive state
  bool     inFrame_     = false;
  uint8_t  rxBuf_[HEADER_LEN + MAX_PAYLOAD + CRC_LEN];
  uint8_t  rxPos_       = 0;
  uint8_t  rxNeed_      = 0;
  uint32_t lastByteMs_  = 0;
  bool     resyncing_   = false;
  bool     rxEver_      = false;
  uint32_t lastRxMs_    = 0;
  int16_t  lastRelSeq_  = -1;
  uint32_t lastRelMs_   = 0;

  // transmit state
  uint8_t  txSeq_       = 0;
  Pending  txQueue_[TX_QUEUE_LEN];
  uint8_t  txHead_      = 0;
  uint8_t  txCount_     = 0;

  LinkStats stats_;
};

}  // namespace c3link
