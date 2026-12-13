// Register-level driver for the MPU6050 and MPU6500 family over I2C. Register addresses and scale
// factors are from the InvenSense MPU-6000/6050 and MPU-6500 register maps. Every register this
// driver uses has the same address and meaning on both chips, except ACCEL_CONFIG2 (0x1D), which
// exists only on the MPU6500 family and is therefore written only there.
#pragma once
#include <Arduino.h>
#include <Wire.h>

namespace sf {

struct ImuRaw {
  int16_t ax, ay, az, temp, gx, gy, gz;
  bool sameAs(const ImuRaw& o) const {
    return ax == o.ax && ay == o.ay && az == o.az && gx == o.gx && gy == o.gy && gz == o.gz && temp == o.temp;
  }
};

enum class ImuInit : uint8_t { Ok, NoResponse, WrongId, ConfigFailed };
const char* toString(ImuInit r);

class Mpu6500 {
 public:
  static constexpr uint8_t REG_SMPLRT_DIV = 0x19, REG_CONFIG = 0x1A, REG_GYRO_CONFIG = 0x1B,
                           REG_ACCEL_CONFIG = 0x1C, REG_ACCEL_CONFIG2 = 0x1D, REG_ACCEL_XOUT_H = 0x3B,
                           REG_PWR_MGMT_1 = 0x6B, REG_WHO_AM_I = 0x75;
  static constexpr float kAccelLsbPerG = 8192.0f;   // ACCEL_FS_SEL = 1, +/-4 g
  static constexpr float kGyroLsbPerDps = 65.5f;    // GYRO_FS_SEL = 1, +/-500 deg/s
  static constexpr int16_t kSaturation = 32000;     // close to full scale

  void attach(TwoWire* bus, uint8_t address) { bus_ = bus; addr_ = address; }
  uint8_t address() const { return addr_; }

  // Probe, check WHO_AM_I, reset and configure. expectedId / allowUnknown from sf_config.h.
  ImuInit begin(uint8_t expectedId, bool allowUnknown);
  bool readWhoAmI(uint8_t& id);
  uint8_t lastWhoAmI() const { return who_; }
  bool read(ImuRaw& out);   // one burst read of accel, temperature, gyro

  // Chip IDs read from WHO_AM_I (0x75) [DATASHEET]: 0x68 MPU6050, 0x70 MPU6500, 0x71 MPU9250,
  // 0x73 MPU9255. 0x72 and 0x98 are reported by widely sold MPU6050 clones that use the same
  // registers. Any other ID is refused unless SF_IMU_ALLOW_UNKNOWN_ID is 1.
  static bool registerCompatible(uint8_t id) {
    return id == 0x68 || id == 0x70 || id == 0x71 || id == 0x73 || id == 0x72 || id == 0x98;
  }
  static const char* chipName(uint8_t id) {
    switch (id) {
      case 0x68: return "MPU6050";
      case 0x70: return "MPU6500";
      case 0x71: return "MPU9250";
      case 0x73: return "MPU9255";
      case 0x72: case 0x98: return "MPU6050 clone";
      default: return "unknown chip";
    }
  }
  bool isMpu6050() const { return who_ == 0x68 || who_ == 0x72 || who_ == 0x98; }
  // Temperature formula differs between the two families [DATASHEET].
  float tempC(int16_t raw) const { return isMpu6050() ? raw / 340.0f + 36.53f : raw / 333.87f + 21.0f; }

 private:
  bool writeReg(uint8_t reg, uint8_t value);
  bool readRegs(uint8_t reg, uint8_t* buf, uint8_t n);
  TwoWire* bus_ = nullptr;
  uint8_t addr_ = 0x68, who_ = 0;
};

}  // namespace sf
