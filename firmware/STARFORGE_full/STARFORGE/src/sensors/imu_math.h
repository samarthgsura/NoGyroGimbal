// IMU maths with no hardware dependency (host-testable): axis mapping, running statistics and
// the six-position accelerometer calibration.
#pragma once
#include <math.h>
#include <stdint.h>

namespace sf {

struct Vec3 {
  float x = 0, y = 0, z = 0;
  float operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
  float& operator[](int i) { return i == 0 ? x : i == 1 ? y : z; }
  float norm() const { return sqrtf(x * x + y * y + z * z); }
};

// map[k] = signed board-axis index (1..3) that becomes gimbal axis k.
inline Vec3 mapAxes(const Vec3& board, const int8_t map[3]) {
  Vec3 out;
  for (int k = 0; k < 3; ++k) {
    int8_t m = map[k];
    int idx = (m > 0 ? m : -m) - 1;
    float v = (idx >= 0 && idx < 3) ? board[idx] : 0.0f;
    out[k] = m > 0 ? v : -v;
  }
  return out;
}

inline bool validAxisMap(const int8_t map[3]) {
  bool used[3] = {false, false, false};
  for (int k = 0; k < 3; ++k) {
    int idx = (map[k] > 0 ? map[k] : -map[k]) - 1;
    if (idx < 0 || idx > 2 || used[idx]) return false;
    used[idx] = true;
  }
  return true;
}

// Welford running mean / standard deviation for three axes.
struct Stats3 {
  uint32_t n = 0;
  Vec3 mean, m2;
  void reset() { *this = Stats3(); }
  void add(const Vec3& v) {
    ++n;
    for (int k = 0; k < 3; ++k) {
      float d = v[k] - mean[k];
      mean[k] += d / n;
      m2[k] += d * (v[k] - mean[k]);
    }
  }
  float stdDev(int k) const { return n > 1 ? sqrtf(m2[k] / (n - 1)) : 0.0f; }
  float maxStdDev() const {
    float a = stdDev(0), b = stdDev(1), c = stdDev(2);
    return a > b ? (a > c ? a : c) : (b > c ? b : c);
  }
};

// Per-axis accelerometer model: corrected = (raw - offset) / scale, in g.
struct AccelCal {
  Vec3 offset;
  Vec3 scale{1, 1, 1};
  Vec3 apply(const Vec3& raw) const {
    Vec3 o;
    for (int k = 0; k < 3; ++k) o[k] = (raw[k] - offset[k]) / (scale[k] != 0 ? scale[k] : 1.0f);
    return o;
  }
};

// Six-position calibration: each board axis pointed straight up (+1 g) and straight down (-1 g).
// Positions are numbered 0:+X 1:-X 2:+Y 3:-Y 4:+Z 5:-Z (board axes, before mapping).
class SixPositionCal {
 public:
  void reset() { have_ = 0; }
  static int axisOf(int pos) { return pos / 2; }
  static bool isUp(int pos) { return pos % 2 == 0; }

  // mean = board-axis mean over a still period, in g (uncalibrated). Returns false if the chosen
  // axis is not the one carrying gravity (|value| must be the largest and above 0.8 g).
  bool record(int pos, const Vec3& mean) {
    if (pos < 0 || pos > 5) return false;
    int ax = axisOf(pos);
    float v = mean[ax];
    for (int k = 0; k < 3; ++k)
      if (k != ax && fabsf(mean[k]) > fabsf(v)) return false;
    if ((isUp(pos) && v < 0.8f) || (!isUp(pos) && v > -0.8f)) return false;
    val_[pos] = v;
    have_ |= (uint8_t)(1u << pos);
    return true;
  }
  bool complete() const { return have_ == 0x3F; }
  uint8_t recordedMask() const { return have_; }

  bool solve(AccelCal& out) const {
    if (!complete()) return false;
    for (int ax = 0; ax < 3; ++ax) {
      float up = val_[2 * ax], dn = val_[2 * ax + 1];
      float scale = (up - dn) / 2.0f;
      if (scale < 0.8f || scale > 1.2f) return false;   // implausible: more than 20 % gain error
      out.offset[ax] = (up + dn) / 2.0f;
      out.scale[ax] = scale;
    }
    return true;
  }

 private:
  float val_[6] = {0, 0, 0, 0, 0, 0};
  uint8_t have_ = 0;
};

}  // namespace sf
