// c3_gesture.h — turns raw touch samples (finger down + x/y) into
// tap / double tap / swipe events. Pure logic, no hardware, so it is
// host-testable. Call update() every touch poll (~15 ms).
//
// A single tap is reported DOUBLE_TAP_MS after release, once it is certain
// no second tap is coming. That delay is the price of having both gestures.

#pragma once
#include <stdint.h>
#include <stdlib.h>

class C3Gesture {
 public:
  enum Event : uint8_t { NONE, TAP, DOUBLE_TAP, SWIPE_LEFT, SWIPE_RIGHT, SWIPE_UP, SWIPE_DOWN };

  static constexpr int16_t  SWIPE_PX      = 40;   // travel that makes a swipe
  static constexpr int16_t  TAP_MOVE_PX   = 20;   // max wander for a tap
  static constexpr uint32_t TAP_MAX_MS    = 400;  // max press length for a tap
  static constexpr uint32_t DOUBLE_TAP_MS = 300;  // window for the second tap

  Event update(bool touched, int16_t x, int16_t y, uint32_t now) {
    if (touched) {
      if (!down_) {
        down_ = true;
        swiped_ = false;
        sx_ = lx_ = x;
        sy_ = ly_ = y;
        downAt_ = now;
        return NONE;
      }
      lx_ = x;
      ly_ = y;
      if (!swiped_) {
        int dx = lx_ - sx_, dy = ly_ - sy_;
        if (abs(dx) >= SWIPE_PX && abs(dx) > abs(dy)) {
          swiped_ = true;
          tapPending_ = false;
          return dx < 0 ? SWIPE_LEFT : SWIPE_RIGHT;
        }
        if (abs(dy) >= SWIPE_PX && abs(dy) > abs(dx)) {
          swiped_ = true;
          tapPending_ = false;
          return dy < 0 ? SWIPE_UP : SWIPE_DOWN;
        }
      }
      return NONE;
    }

    // finger up
    if (down_) {
      down_ = false;
      int dx = lx_ - sx_, dy = ly_ - sy_;
      bool isTap = !swiped_ && abs(dx) < TAP_MOVE_PX && abs(dy) < TAP_MOVE_PX &&
                   (uint32_t)(now - downAt_) <= TAP_MAX_MS;
      if (isTap) {
        if (tapPending_ && (uint32_t)(now - tapAt_) <= DOUBLE_TAP_MS) {
          tapPending_ = false;
          return DOUBLE_TAP;
        }
        tapPending_ = true;
        tapAt_ = now;
      }
      return NONE;
    }

    if (tapPending_ && (uint32_t)(now - tapAt_) > DOUBLE_TAP_MS) {
      tapPending_ = false;
      return TAP;
    }
    return NONE;
  }

 private:
  bool     down_ = false, swiped_ = false, tapPending_ = false;
  int16_t  sx_ = 0, sy_ = 0, lx_ = 0, ly_ = 0;
  uint32_t downAt_ = 0, tapAt_ = 0;
};
