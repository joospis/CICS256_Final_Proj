#pragma once

#include <math.h>
#include <stddef.h>

namespace beacon {

constexpr size_t SENSOR_COUNT = 8;
constexpr size_t ROLLING_FRAMES = 8;
constexpr size_t MIN_FRAMES = 5;
constexpr size_t CAL_FRAMES = 40;       // minimum for one complete calibration turn
constexpr float MIN_FRAME_US = 200.0f;  // total calibrated LOW time across the ring
constexpr float CONFIDENCE_Z = 2.0f;
constexpr float MIN_RESULTANT = 0.03f;  // suppress small, steady asymmetries

struct Reading {
  bool clearDirection;
  float headingDeg;  // positive counterclockwise from the front, viewed from above
  float confidence;  // length of the rolling mean of unit-normalized burst vectors
  float totalUs;     // calibrated LOW time in the newest burst
};

class Window {
 public:
  void clear() { count_ = head_ = 0; }

  Reading push(const float raw[], const float gain[]) {
    // Unit vectors for sensors 0..7, at successive 45-degree intervals.
    constexpr float diagonal = 0.70710678f;
    constexpr float axisX[] = {1, diagonal, 0, -diagonal, -1, -diagonal, 0, diagonal};
    constexpr float axisY[] = {0, diagonal, 1, diagonal, 0, -diagonal, -1, -diagonal};
    float x = 0, y = 0, total = 0;
    for (size_t i = 0; i < SENSOR_COUNT; ++i) {
      float strength = raw[i] * gain[i];
      total += strength;
      x += strength * axisX[i];
      y += strength * axisY[i];
    }
    if (!isfinite(total) || total < MIN_FRAME_US) {
      clear();
      return {false, 0, 0, total};
    }

    history_[head_] = {x / total, y / total};
    head_ = (head_ + 1) % ROLLING_FRAMES;
    if (count_ < ROLLING_FRAMES) ++count_;

    float meanX = 0, meanY = 0;
    for (size_t i = 0; i < count_; ++i) {
      meanX += history_[i].x;
      meanY += history_[i].y;
    }
    meanX /= count_;
    meanY /= count_;
    float magnitude = hypotf(meanX, meanY);
    Reading result = {false, 0, magnitude, total};
    if (count_ < MIN_FRAMES || magnitude < MIN_RESULTANT) return result;

    // RMS uncertainty of the mean vector, using both component variances.
    float sumSquaredError = 0;
    for (size_t i = 0; i < count_; ++i) {
      float dx = history_[i].x - meanX;
      float dy = history_[i].y - meanY;
      sumSquaredError += dx * dx + dy * dy;
    }
    float standardError = sqrtf(sumSquaredError / (count_ * (count_ - 1)));
    if (magnitude >= CONFIDENCE_Z * standardError) {
      result.clearDirection = true;
      result.headingDeg = atan2f(meanY, meanX) * 57.2957795f;
    }
    return result;
  }

 private:
  struct Vector { float x, y; };
  Vector history_[ROLLING_FRAMES];
  size_t head_ = 0, count_ = 0;
};

class Calibration {
 public:
  void clear() {
    count_ = 0;
    for (double &sum : sums_) sum = 0;
  }

  void add(const float raw[]) {
    float total = 0;
    for (size_t i = 0; i < SENSOR_COUNT; ++i) total += raw[i];
    if (total < MIN_FRAME_US) return;
    for (size_t i = 0; i < SENSOR_COUNT; ++i) sums_[i] += raw[i];
    ++count_;
  }

  size_t count() const { return count_; }

  bool gains(float out[]) const {
    if (count_ < CAL_FRAMES) return false;
    double overall = 0;
    for (double sum : sums_) {
      if (sum <= 0 || !isfinite(sum)) return false;
      overall += sum;
    }
    overall /= SENSOR_COUNT;
    // Equal sample counts cancel in the ratio of the two means.
    for (size_t i = 0; i < SENSOR_COUNT; ++i) out[i] = overall / sums_[i];
    return true;
  }

 private:
  double sums_[SENSOR_COUNT] = {};
  size_t count_ = 0;
};

}  // namespace beacon
