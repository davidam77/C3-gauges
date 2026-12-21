// C3Link.cpp — see C3Link.h for the frame format.

#include "C3Link.h"
#include <string.h>

namespace c3link {

void Link::begin(Stream &port, FrameHandler handler, void *ctx) {
  port_    = &port;
  handler_ = handler;
  ctx_     = ctx;
  inFrame_ = false;
  rxEver_  = false;
  txCount_ = 0;
  txHead_  = 0;
  lastRelSeq_ = -1;
  stats_ = LinkStats();
}

uint16_t Link::crc16(const uint8_t *data, size_t len, uint16_t crc) {
  // CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no xor-out.
  while (len--) {
    crc ^= (uint16_t)(*data++) << 8;
    for (uint8_t i = 0; i < 8; i++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

bool Link::connected() const {
  return rxEver_ && (uint32_t)(millis() - lastRxMs_) < LINK_TIMEOUT_MS;
}

uint32_t Link::msSinceLastRx() const {
  return rxEver_ ? (uint32_t)(millis() - lastRxMs_) : UINT32_MAX;
}

// ---------------------------------------------------------------------------
// Transmit
// ---------------------------------------------------------------------------

bool Link::writeFrame(uint8_t type, uint8_t seq, uint8_t flags, const uint8_t *payload, uint8_t len) {
  if (!port_ || len > MAX_PAYLOAD) return false;

  uint8_t frame[MAX_FRAME];
  uint8_t n = 0;
  frame[n++] = SOF;
  frame[n++] = len;
  frame[n++] = type;
  frame[n++] = seq;
  frame[n++] = flags;
  if (len) {
    memcpy(&frame[n], payload, len);
    n += len;
  }
  uint16_t crc = crc16(&frame[1], HEADER_LEN + len);
  frame[n++] = (uint8_t)(crc & 0xFF);
  frame[n++] = (uint8_t)(crc >> 8);

  // Never block the caller: if the UART TX buffer can't take the whole frame,
  // skip it. State frames are re-sent anyway; reliable frames get retried.
  if (port_->availableForWrite() < (int)n) {
    stats_.txBusy++;
    return false;
  }
  port_->write(frame, n);
  stats_.txFrames++;
  return true;
}

bool Link::send(uint8_t type, const void *payload, uint8_t len) {
  return writeFrame(type, txSeq_++, 0, (const uint8_t *)payload, len);
}

bool Link::sendReliable(uint8_t type, const void *payload, uint8_t len) {
  if (len > MAX_PAYLOAD || txCount_ >= TX_QUEUE_LEN) {
    stats_.txDropped++;
    return false;
  }
  Pending &p = txQueue_[(txHead_ + txCount_) % TX_QUEUE_LEN];
  p.type  = type;
  p.seq   = txSeq_++;
  p.len   = len;
  p.tries = 0;
  p.lastSendMs = 0;
  if (len) memcpy(p.payload, payload, len);
  txCount_++;
  serviceReliable(millis());  // send right away if it is at the head
  return true;
}

void Link::sendAck(uint8_t seq) {
  writeFrame(MSG_ACK, seq, 0, nullptr, 0);
}

void Link::serviceReliable(uint32_t now) {
  if (txCount_ == 0) return;
  Pending &p = txQueue_[txHead_];

  if (p.tries > 0 && (uint32_t)(now - p.lastSendMs) < ACK_TIMEOUT_MS) return;  // still waiting

  if (p.tries > MAX_RETRIES) {  // 1 first try + MAX_RETRIES retries used up
    stats_.txDropped++;
    txHead_ = (txHead_ + 1) % TX_QUEUE_LEN;
    txCount_--;
    serviceReliable(now);       // start the next one
    return;
  }

  if (p.tries > 0) stats_.txRetries++;
  // Count the attempt even if the TX buffer was full, so a stuck port still
  // times out and drops instead of retrying forever.
  writeFrame(p.type, p.seq, FLAG_ACK_REQ, p.payload, p.len);
  p.tries++;
  p.lastSendMs = now;
}

// ---------------------------------------------------------------------------
// Receive
// ---------------------------------------------------------------------------

void Link::poll() {
  if (!port_) return;
  uint32_t now = millis();

  // Bound the work per call so a flood of bytes can't starve the UI loop.
  int budget = 256;
  while (budget-- > 0 && port_->available() > 0) {
    int c = port_->read();
    if (c < 0) break;
    handleByte((uint8_t)c, now);
  }

  serviceReliable(now);
}

void Link::handleByte(uint8_t b, uint32_t now) {
  if (inFrame_ && (uint32_t)(now - lastByteMs_) > BYTE_TIMEOUT_MS) {
    stats_.rxFramingErrors++;   // partial frame went stale
    inFrame_ = false;
  }
  lastByteMs_ = now;

  if (!inFrame_) {
    if (b == SOF) {
      inFrame_ = true;
      rxPos_   = 0;
      rxNeed_  = HEADER_LEN + CRC_LEN;  // grows once LEN is known
    }
    return;
  }

  if (rxPos_ == 0) {  // LEN byte
    if (b > MAX_PAYLOAD) {
      stats_.rxFramingErrors++;
      // The "length" may really be the SOF of the next frame — resync on it.
      inFrame_ = (b == SOF);
      rxPos_ = 0;
      return;
    }
    rxNeed_ = HEADER_LEN + b + CRC_LEN;
  }

  rxBuf_[rxPos_++] = b;
  if (rxPos_ < rxNeed_) return;

  inFrame_ = false;
  handleFrame(now);
}

void Link::handleFrame(uint32_t now) {
  const uint8_t len   = rxBuf_[0];
  const uint8_t type  = rxBuf_[1];
  const uint8_t seq   = rxBuf_[2];
  const uint8_t flags = rxBuf_[3];
  const uint8_t *payload = &rxBuf_[HEADER_LEN];

  uint16_t rxCrc = (uint16_t)rxBuf_[HEADER_LEN + len] | ((uint16_t)rxBuf_[HEADER_LEN + len + 1] << 8);
  if (crc16(rxBuf_, HEADER_LEN + len) != rxCrc) {
    stats_.rxCrcErrors++;
    // A dropped byte often means we swallowed the start of the NEXT frame.
    // Rescan what we buffered for another SOF and re-parse from there.
    // (One level only, so a pathological stream can't recurse deeply.)
    if (!resyncing_) {
      uint8_t n = HEADER_LEN + len + CRC_LEN;
      for (uint8_t i = 1; i < n; i++) {
        if (rxBuf_[i] != SOF) continue;
        uint8_t tail[sizeof(rxBuf_)];
        uint8_t tn = n - i;
        memcpy(tail, &rxBuf_[i], tn);
        resyncing_ = true;
        for (uint8_t k = 0; k < tn; k++) handleByte(tail[k], now);
        resyncing_ = false;
        break;
      }
    }
    return;
  }

  stats_.rxFrames++;
  rxEver_   = true;
  lastRxMs_ = now;

  if (type == MSG_ACK) {
    if (txCount_ > 0 && txQueue_[txHead_].seq == seq && txQueue_[txHead_].tries > 0) {
      txHead_ = (txHead_ + 1) % TX_QUEUE_LEN;
      txCount_--;
      serviceReliable(now);  // send the next queued event immediately
    }
    return;
  }

  if (flags & FLAG_ACK_REQ) {
    sendAck(seq);  // always ack, even duplicates — our previous ack may have been lost
    if (lastRelSeq_ == (int16_t)seq && (uint32_t)(now - lastRelMs_) < DEDUP_WINDOW_MS) {
      stats_.rxDuplicates++;
      return;
    }
    lastRelSeq_ = seq;
    lastRelMs_  = now;
  }

  if (handler_) handler_(type, payload, len, ctx_);
}

}  // namespace c3link
