// Display and touch abstraction for the TPM408-2.8 TFT (replaces the OLED entirely).
// The application only ever talks to IDisplay / ITouch through DisplayManager, so the real driver
// can be added once the controller chips are identified, without touching the rest.
#pragma once
#include <stdint.h>

namespace sf {

// Everything a screen might show. Filled by the application, read by the driver.
struct UiSnapshot {
  uint32_t uptimeMs = 0;
  const char* mode = "";
  const char* note = "";
  const char* baseHealth = "";
  const char* payloadHealth = "";
  float baseRoll = 0, basePitch = 0, payloadRoll = 0, payloadPitch = 0;
  float targetRoll = 0, targetPitch = 0;
  float jointRoll = 0, jointPitch = 0;
  bool servosArmed = false, pinsVerified = false;
};

struct TouchPoint {
  int16_t x = 0, y = 0;
  bool pressed = false;
};

class IDisplay {
 public:
  virtual ~IDisplay() {}
  virtual bool begin() = 0;
  virtual bool ready() const = 0;
  virtual void render(const UiSnapshot& s) = 0;
  virtual const char* name() const = 0;
};

class ITouch {
 public:
  virtual ~ITouch() {}
  virtual bool begin() = 0;
  virtual bool read(TouchPoint& p) = 0;
  virtual const char* name() const = 0;
};

// Placeholder drivers used until the hardware is identified.
class NullDisplay : public IDisplay {
 public:
  bool begin() override { return true; }
  bool ready() const override { return false; }
  void render(const UiSnapshot&) override {}
  const char* name() const override { return "none (TPM408-2.8 controller not identified yet)"; }
};

class NullTouch : public ITouch {
 public:
  bool begin() override { return true; }
  bool read(TouchPoint& p) override { p.pressed = false; return false; }
  const char* name() const override { return "none (touch controller not identified yet)"; }
};

class DisplayManager {
 public:
  bool begin();                       // picks the drivers chosen in sf_config.h
  void render(const UiSnapshot& s);
  bool pollTouch(TouchPoint& p);
  const IDisplay& display() const { return *display_; }
  const ITouch& touch() const { return *touch_; }

 private:
  IDisplay* display_ = nullptr;
  ITouch* touch_ = nullptr;
};

}  // namespace sf
