#pragma once

#include <math.h>

struct WheelSpeeds {
  int left;
  int right;
};

// Sensor indices increase counterclockwise. Slow the left wheel for a
// positive bearing and turn in place once the beacon is well off-axis.
inline WheelSpeeds followHeading(float headingDeg, int speed) {
  constexpr float pivotAngleDeg = 75.0f;
  float fraction = fminf(1.0f, fabsf(headingDeg) / pivotAngleDeg);
  int turn = lroundf(speed * fraction);
  int forward = speed - turn;
  if (headingDeg < 0) turn = -turn;
  return {forward - turn, forward + turn};
}
