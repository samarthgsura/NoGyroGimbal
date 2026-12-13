#include "imu_channel.h"

#include "../config/sf_config.h"

namespace sf {

const char* toString(ImuHealth h) {
  switch (h) {
    case ImuHealth::NotStarted: return "NOT STARTED";
    case ImuHealth::Ok: return "OK";
    case ImuHealth::Degraded: return "DEGRADED";
    case ImuHealth::Failed: return "FAILED";
  }
  return "?";
}

ImuChannel::ImuChannel(const char* name, const int8_t map[3]) : name_(name) {
  for (int k = 0; k < 3; ++k) map_[k] = map[k];
  filter_.setAlpha(SF_FUSION_ALPHA);
}

void ImuChannel::attach(TwoWire* bus, uint8_t address) { dev_.attach(bus, address); }

bool ImuChannel::begin(uint8_t expectedId, bool allowUnknown) {
  expectedId_ = expectedId;
  allowUnknown_ = allowUnknown;
  flags_ &= ~(IMU_NO_RESPONSE | IMU_WRONG_ID);
  if (!validAxisMap(map_)) {
    Serial.printf("# %s IMU: invalid axis map in sf_config.h\n", name_);
    health_ = ImuHealth::Failed;
    return false;
  }
  ImuInit r = dev_.begin(expectedId, allowUnknown);
  Serial.printf("# %s IMU at 0x%02X: %s (WHO_AM_I 0x%02X = %s)\n", name_, dev_.address(), toString(r),
                dev_.lastWhoAmI(), Mpu6500::chipName(dev_.lastWhoAmI()));
  if (r != ImuInit::Ok) {
    flags_ |= (r == ImuInit::WrongId) ? IMU_WRONG_ID : IMU_NO_RESPONSE;
    health_ = ImuHealth::Failed;
    return false;
  }
  if (!Mpu6500::registerCompatible(dev_.lastWhoAmI())) Serial.printf("# %s IMU: WARNING unknown chip id accepted\n", name_);
  consecFails_ = 0;
  frozenCount_ = 0;
  lastGoodMs_ = millis();
  Vec3 a, g;
  if (readScaled(a, g)) filter_.reset(mapAxes(cal_.accel.apply(a), map_));
  health_ = ImuHealth::Ok;
  return true;
}

bool ImuChannel::readScaled(Vec3& a, Vec3& g) {
  ImuRaw r;
  if (!dev_.read(r)) return false;
  prevRaw_ = raw_;
  raw_ = r;
  a.x = r.ax / Mpu6500::kAccelLsbPerG; a.y = r.ay / Mpu6500::kAccelLsbPerG; a.z = r.az / Mpu6500::kAccelLsbPerG;
  g.x = r.gx / Mpu6500::kGyroLsbPerDps; g.y = r.gy / Mpu6500::kGyroLsbPerDps; g.z = r.gz / Mpu6500::kGyroLsbPerDps;
  return true;
}

void ImuChannel::update(uint32_t nowMs, float dt) {
  if (health_ == ImuHealth::NotStarted) return;
  if (health_ == ImuHealth::Failed) {
    if (nowMs - lastRetryMs_ >= SF_IMU_RETRY_MS) {   // try to recover
      lastRetryMs_ = nowMs;
      begin(expectedId_, allowUnknown_);
    }
    return;
  }
  // periodic identity check: catches a sensor swapped, reset or replaced by bus noise
  if (nowMs - lastIdCheckMs_ >= SF_IMU_ID_CHECK_MS) {
    lastIdCheckMs_ = nowMs;
    uint8_t id = 0;
    if (dev_.readWhoAmI(id) && id != expectedId_ && !Mpu6500::registerCompatible(id) && !allowUnknown_) {
      flags_ |= IMU_WRONG_ID;
      health_ = ImuHealth::Failed;
      Serial.printf("# %s IMU: WHO_AM_I changed to 0x%02X\n", name_, id);
      return;
    }
  }
  Vec3 a, g;
  if (!readScaled(a, g)) {
    ++badReads_;
    if (consecFails_ < 255) ++consecFails_;
    evaluateHealth(nowMs);
    return;
  }
  ++goodReads_;
  consecFails_ = 0;
  lastGoodMs_ = nowMs;
  frozenCount_ = raw_.sameAs(prevRaw_) ? (uint16_t)(frozenCount_ + 1) : 0;
  bool sat = abs(raw_.gx) > Mpu6500::kSaturation || abs(raw_.gy) > Mpu6500::kSaturation ||
             abs(raw_.gz) > Mpu6500::kSaturation;

  Vec3 accel = mapAxes(cal_.accel.apply(a), map_);
  Vec3 gyro = mapAxes(g, map_);
  for (int k = 0; k < 3; ++k) gyro[k] -= cal_.gyroBiasDps[k];
  float mag = accel.norm();
  bool trust = mag > SF_ACCEL_TRUST_MIN_G && mag < SF_ACCEL_TRUST_MAX_G;

  sample_.accelG = accel;
  sample_.gyroDps = gyro;
  sample_.tempC = dev_.tempC(raw_.temp);
  sample_.tMs = nowMs;
  filter_.update(gyro, accel, dt, trust);

  flags_ &= ~(IMU_GYRO_SATURATED | IMU_ACCEL_UNTRUSTED | IMU_READ_ERRORS | IMU_STALE | IMU_FROZEN |
              IMU_NO_RESPONSE | IMU_WRONG_ID);
  if (sat) flags_ |= IMU_GYRO_SATURATED;
  if (!trust) flags_ |= IMU_ACCEL_UNTRUSTED;
  evaluateHealth(nowMs);
}

void ImuChannel::evaluateHealth(uint32_t nowMs) {
  if (cal_.gyroDone) flags_ &= ~IMU_NOT_CALIBRATED; else flags_ |= IMU_NOT_CALIBRATED;
  if (consecFails_ > 0) flags_ |= IMU_READ_ERRORS;
  if (nowMs - lastGoodMs_ > SF_IMU_STALE_MS) flags_ |= IMU_STALE;
  if (frozenCount_ >= SF_IMU_FROZEN_SAMPLES) flags_ |= IMU_FROZEN;

  if (consecFails_ >= SF_IMU_FAIL_LIMIT || (flags_ & (IMU_STALE | IMU_FROZEN))) {
    if (health_ != ImuHealth::Failed) Serial.printf("# %s IMU: FAILED (flags 0x%04X)\n", name_, flags_);
    health_ = ImuHealth::Failed;
    lastRetryMs_ = nowMs;
  } else if (flags_ & (IMU_GYRO_SATURATED | IMU_ACCEL_UNTRUSTED | IMU_NOT_CALIBRATED | IMU_READ_ERRORS)) {
    health_ = ImuHealth::Degraded;
  } else {
    health_ = ImuHealth::Ok;
  }
}

Attitude ImuChannel::attitude() const {
  Attitude a = filter_.attitude();
  a.roll -= cal_.rollZeroDeg;
  a.pitch -= cal_.pitchZeroDeg;
  return a;
}

CalResult ImuChannel::calibrateGyro(uint32_t samples, float maxStd) {
  CalResult res;
  Stats3 st;
  uint32_t tries = 0;
  while (st.n < samples && tries < samples * 2) {
    ++tries;
    Vec3 a, g;
    if (readScaled(a, g)) st.add(mapAxes(g, map_));
    delay(1000 / SF_IMU_HZ);
  }
  res.mean = st.mean;
  res.worstStd = st.maxStdDev();
  if (st.n < samples) { res.reason = "too many read errors"; return res; }
  if (res.worstStd > maxStd) { res.reason = "sensor moved - keep it completely still"; return res; }
  cal_.gyroBiasDps = st.mean;
  cal_.gyroDone = true;
  res.ok = true;
  return res;
}

CalResult ImuChannel::measureAccelPosition(int pos, uint32_t samples, float maxStd) {
  CalResult res;
  Stats3 st;
  uint32_t tries = 0;
  while (st.n < samples && tries < samples * 2) {
    ++tries;
    Vec3 a, g;
    if (readScaled(a, g)) st.add(a);   // board axes, uncalibrated
    delay(1000 / SF_IMU_HZ);
  }
  res.mean = st.mean;
  res.worstStd = st.maxStdDev();
  if (st.n < samples) { res.reason = "too many read errors"; return res; }
  if (res.worstStd > maxStd) { res.reason = "sensor moved - keep it completely still"; return res; }
  if (!six_.record(pos, st.mean)) { res.reason = "that axis is not pointing straight up/down"; return res; }
  res.ok = true;
  return res;
}

bool ImuChannel::finishAccelCalibration() {
  AccelCal c;
  if (!six_.solve(c)) return false;
  cal_.accel = c;
  cal_.accelDone = true;
  return true;
}

bool ImuChannel::captureLevel() {
  if (!usable()) return false;
  Attitude a = filter_.attitude();
  cal_.rollZeroDeg = a.roll;
  cal_.pitchZeroDeg = a.pitch;
  cal_.levelDone = true;
  return true;
}

}  // namespace sf
