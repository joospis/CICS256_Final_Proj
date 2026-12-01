// Run from the repo root: c++ -std=c++11 tests/beacon_direction.cpp -o /tmp/beacon-test && /tmp/beacon-test
#include "../WiFiController/BeaconDirection.h"
#include "../WiFiController/FollowDrive.h"

#include <cassert>
#include <cmath>
#include <cstdio>

using beacon::Calibration;
using beacon::Reading;
using beacon::Window;

namespace {
using Samples = float[beacon::SENSOR_COUNT];
const Samples unity = {1, 1, 1, 1, 1, 1, 1, 1};

bool near(float a, float b) {
  return std::fabs(a - b) < 0.001f;
}

void checkSectors() {
  for (size_t sensor = 0; sensor < beacon::SENSOR_COUNT; ++sensor) {
    Window window{};
    Samples raw{};
    raw[sensor] = 1000;
    for (size_t n = 1; n < beacon::MIN_FRAMES; ++n)
      assert(!window.push(raw, unity).clearDirection);
    const Reading r = window.push(raw, unity);
    assert(r.clearDirection && near(r.confidence, 1));
    const float expected = static_cast<float>(sensor * 45);
    assert(near(std::remainder(r.headingDeg - expected, 360.0f), 0));
    assert(near(r.totalUs, 1000));
    window.clear();
    assert(!window.push(raw, unity).clearDirection);
  }
}

void checkVectorAveraging() {
  Window window{};
  Samples leftRear{}, rightRear{};
  leftRear[3] = 500;
  leftRear[4] = 500;
  rightRear[4] = 1500;
  rightRear[5] = 1500;
  Reading r{};
  // The two bearings straddle 180 degrees. Brightness differs by a factor of three.
  for (size_t n = 0; n < 2 * beacon::ROLLING_FRAMES; ++n)
    r = window.push(n % 2 ? leftRear : rightRear, unity);
  assert(r.clearDirection && near(std::fabs(r.headingDeg), 180));
  assert(near(r.confidence, (1 + std::sqrt(0.5f)) / 2));

  Samples front{};
  front[0] = 1000;
  for (size_t n = 0; n < beacon::ROLLING_FRAMES; ++n)
    r = window.push(front, unity);
  assert(r.clearDirection && near(r.headingDeg, 0) && near(r.confidence, 1));
  front[0] = 1;
  assert(!window.push(front, unity).clearDirection);
  front[0] = 1000;
  assert(!window.push(front, unity).clearDirection);
}

void checkIndeterminateDirection() {
  Window window{};
  Samples uniform = {500, 500, 500, 500, 500, 500, 500, 500};
  for (size_t n = 0; n < beacon::ROLLING_FRAMES; ++n)
    assert(!window.push(uniform, unity).clearDirection);

  // Five front and three rear frames give a nonzero resultant below two SE.
  window.clear();
  Reading r{};
  for (unsigned n = 0; n < 8; ++n) {
    Samples raw{};
    raw[n < 5 ? 0 : 4] = 1000;
    r = window.push(raw, unity);
  }
  assert(near(r.confidence, 0.25f) && !r.clearDirection);
}

void checkCalibration() {
  Calibration calibration{};
  Samples raw{}, gains{};
  raw[2] = 1;
  calibration.add(raw);
  assert(calibration.count() == 0);
  // Simulate five turns with each of the eight sensors exposed in turn. Sensor 0
  // is half as sensitive, requiring twice the gain of its neighbours.
  for (unsigned n = 0; n < 40; ++n) {
    Samples exposure{};
    exposure[n % 8] = n % 8 ? 1000 : 500;
    calibration.add(exposure);
    if (n < 39) assert(!calibration.gains(gains));
  }
  assert(calibration.gains(gains));
  assert(near(gains[0], 1.875f));
  for (size_t i = 1; i < beacon::SENSOR_COUNT; ++i)
    assert(near(gains[i], 0.9375f));

  Window window{};
  Samples balanced{};
  balanced[0] = 500;
  balanced[2] = 1000;
  Reading r{};
  for (size_t n = 0; n < beacon::MIN_FRAMES; ++n)
    r = window.push(balanced, gains);
  assert(r.clearDirection && near(r.headingDeg, 45));
  assert(near(r.totalUs, 1875));

  calibration.clear();
  assert(calibration.count() == 0);
  for (unsigned n = 0; n < 40; ++n) calibration.add(balanced);
  assert(!calibration.gains(gains));
  assert(near(gains[0], 1.875f));
}

void checkSteering() {
  const int speeds[] = {0, 80, 200, 255};
  for (int speed : speeds) {
    const WheelSpeeds straight = followHeading(0, speed);
    assert(straight.left == speed && straight.right == speed);
    int previousInnerWheel = speed;
    for (int degrees = 1; degrees <= 180; ++degrees) {
      const WheelSpeeds left = followHeading(degrees, speed);
      const WheelSpeeds right = followHeading(-degrees, speed);
      assert(left.left == right.right && left.right == right.left);
      assert(left.right == speed);
      assert(left.left >= -speed && left.left <= previousInnerWheel);
      if (degrees >= 75) assert(left.left == -speed);
      previousInnerWheel = left.left;
    }
    const WheelSpeeds partialTurn = followHeading(25, speed);
    assert(speed == 0 || (partialTurn.left > 0 && partialTurn.left < partialTurn.right));
  }
}
}

int main() {
  checkSectors();
  checkVectorAveraging();
  checkIndeterminateDirection();
  checkCalibration();
  checkSteering();
  std::puts("Beacon direction, calibration, and steering checks passed.");
}
