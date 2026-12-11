#ifndef ROBOT_PUSHER_TARGET_H
#define ROBOT_PUSHER_TARGET_H

#include <Arduino.h>

// Result of target evaluation:
// bearing: -2 hard left, -1 slightly left, 0 ahead,
//          +1 slightly right, +2 hard right.
struct Target {
  bool found;
  int8_t bearing;
  uint16_t distMm;
};

#endif
