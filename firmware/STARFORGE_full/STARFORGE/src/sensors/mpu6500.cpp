#include "mpu6500.h"

namespace sf {

const char* toString(ImuInit r) {
  switch (r) {
    case ImuInit::Ok: return "OK";
    case ImuInit::NoResponse: return "NO RESPONSE";
    case ImuInit::WrongId: return "WRONG WHO_AM_I";
    case ImuInit::ConfigFailed: return "CONFIG FAILED";
  }
  return "?";
}

bool Mpu6500::writeReg(uint8_t reg, uint8_t value) {
  if (!bus_) return false;
  bus_->beginTransmission(addr_);
  bus_->write(reg);
  bus_->write(value);
  return bus_->endTransmission() == 0;
}

bool Mpu6500::readRegs(uint8_t reg, uint8_t* buf, uint8_t n) {
  if (!bus_) return false;
  bus_->beginTransmission(addr_);
  bus_->write(reg);
  if (bus_->endTransmission(false) != 0) return false;
  if (bus_->requestFrom(addr_, n) != n) return false;
  for (uint8_t i = 0; i < n; ++i) buf[i] = (uint8_t)bus_->read();
  return true;
}

bool Mpu6500::readWhoAmI(uint8_t& id) {
  if (!readRegs(REG_WHO_AM_I, &id, 1)) return false;
  who_ = id;
  return true;
}

ImuInit Mpu6500::begin(uint8_t expectedId, bool allowUnknown) {
  // Re-sync: after a board reset a sensor can miss the first frames (seen on the gimbal, 12 Dec 2026).
  // Up to 16 address-only probes give it clock edges to recover; stop at the first ACK.
  if (bus_) {
    for (int i = 0; i < 16; ++i) {
      bus_->beginTransmission(addr_);
      if (bus_->endTransmission() == 0) break;
      delay(1);
    }
  }
  uint8_t id = 0;
  if (!readWhoAmI(id)) return ImuInit::NoResponse;
  if (id != expectedId && !registerCompatible(id) && !allowUnknown) return ImuInit::WrongId;
  if (!writeReg(REG_PWR_MGMT_1, 0x80)) return ImuInit::ConfigFailed;   // device reset
  delay(100);
  bool ok = writeReg(REG_PWR_MGMT_1, 0x01);   // wake, clock = best available (PLL)
  delay(10);
  ok &= writeReg(REG_SMPLRT_DIV, 0x00);       // 1 kHz internal sample rate
  ok &= writeReg(REG_CONFIG, 0x03);           // DLPF: gyro ~41-42 Hz (MPU6050: accel ~44 Hz too)
  ok &= writeReg(REG_GYRO_CONFIG, 0x08);      // +/-500 deg/s
  ok &= writeReg(REG_ACCEL_CONFIG, 0x08);     // +/-4 g
  if (!isMpu6050()) ok &= writeReg(REG_ACCEL_CONFIG2, 0x03);   // MPU6500 family only: accel DLPF ~45 Hz
  if (!ok) return ImuInit::ConfigFailed;
  uint8_t check = 0;
  if (!readRegs(REG_GYRO_CONFIG, &check, 1) || check != 0x08) return ImuInit::ConfigFailed;
  return ImuInit::Ok;
}

bool Mpu6500::read(ImuRaw& o) {
  uint8_t b[14];
  if (!readRegs(REG_ACCEL_XOUT_H, b, 14)) return false;
  auto s16 = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  o.ax = s16(0); o.ay = s16(2); o.az = s16(4);
  o.temp = s16(6);
  o.gx = s16(8); o.gy = s16(10); o.gz = s16(12);
  return true;
}

}  // namespace sf
