// One complete sensor channel: driver + calibration + validity monitoring + pitch/roll fusion.
// Two instances: "base" (lower IMU, feed-forward) and "payload" (upper IMU, feedback).
#pragma once
#include "../fusion/attitude_filter.h"
#include "imu_math.h"
#include "mpu6500.h"

namespace sf {

enum class ImuHealth : uint8_t { NotStarted, Ok, Degraded, Failed };
const char* toString(ImuHealth h);

// Saved in flash per sensor.
struct ImuCalibration {
  Vec3 gyroBiasDps;        // gimbal axes
  AccelCal accel;          // board axes, from the six-position procedure
  float rollZeroDeg = 0;   // mounting offset: subtract from the fused angles
  float pitchZeroDeg = 0;
  bool gyroDone = false, accelDone = false, levelDone = false;
};

struct ImuSample {
  Vec3 accelG, gyroDps;    // calibrated, gimbal axes
  float tempC = 0;
  uint32_t tMs = 0;
};

// Bit flags explaining a Degraded / Failed state.
enum ImuFlag : uint16_t {
  IMU_NO_RESPONSE = 1 << 0,
  IMU_WRONG_ID = 1 << 1,
  IMU_READ_ERRORS = 1 << 2,
  IMU_STALE = 1 << 3,
  IMU_FROZEN = 1 << 4,
  IMU_GYRO_SATURATED = 1 << 5,
  IMU_ACCEL_UNTRUSTED = 1 << 6,   // |a| far from 1 g: tilt from the gyro only for now
  IMU_NOT_CALIBRATED = 1 << 7,    // gyro bias not measured yet
};

struct CalResult {
  bool ok = false;
  float worstStd = 0;
  Vec3 mean;
  const char* reason = "";
};

class ImuChannel {
 public:
  ImuChannel(const char* name, const int8_t map[3]);
  void attach(TwoWire* bus, uint8_t address);
  bool begin(uint8_t expectedId, bool allowUnknown);
  void update(uint32_t nowMs, float dt);   // call at SF_IMU_HZ

  // Calibration (blocking, the sensor must be still). Results are applied, not yet saved.
  CalResult calibrateGyro(uint32_t samples, float maxStdDps);
  CalResult measureAccelPosition(int pos, uint32_t samples, float maxStdG);   // six-position step
  bool finishAccelCalibration();
  void resetAccelCalibration() { six_.reset(); }
  uint8_t accelPositionsDone() const { return six_.recordedMask(); }
  bool captureLevel();                      // current fused angle becomes zero

  ImuCalibration& calibration() { return cal_; }
  const char* name() const { return name_; }
  ImuHealth health() const { return health_; }
  uint16_t flags() const { return flags_; }
  bool usable() const { return health_ == ImuHealth::Ok || health_ == ImuHealth::Degraded; }
  const ImuSample& sample() const { return sample_; }
  const ImuRaw& raw() const { return raw_; }
  Attitude attitude() const;               // fused, mounting offset removed
  Mpu6500& driver() { return dev_; }
  uint32_t goodReads() const { return goodReads_; }
  uint32_t badReads() const { return badReads_; }

 private:
  bool readScaled(Vec3& boardAccel, Vec3& boardGyro);
  void evaluateHealth(uint32_t nowMs);
  const char* name_;
  int8_t map_[3];
  Mpu6500 dev_;
  ImuCalibration cal_;
  SixPositionCal six_;
  AttitudeFilter filter_;
  ImuSample sample_;
  ImuRaw raw_{}, prevRaw_{};
  ImuHealth health_ = ImuHealth::NotStarted;
  uint16_t flags_ = 0;
  uint8_t consecFails_ = 0;
  uint16_t frozenCount_ = 0;
  uint32_t lastGoodMs_ = 0, lastRetryMs_ = 0, lastIdCheckMs_ = 0, goodReads_ = 0, badReads_ = 0;
  uint8_t expectedId_ = 0x70;
  bool allowUnknown_ = false;
};

}  // namespace sf
