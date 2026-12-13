// Fixed-rate scheduling without drift. Pure C++ (host-testable).
#pragma once
#include <stdint.h>

namespace sf {

class RateTimer {
 public:
  explicit RateTimer(uint32_t hz = 1) { setRate(hz); }
  void setRate(uint32_t hz) { period_ = hz ? 1000000u / hz : 1000000u; }
  uint32_t periodUs() const { return period_; }

  // True when a period has elapsed. dtUs gets the real time since the last tick. If the loop fell
  // more than two periods behind, the timer re-synchronises instead of firing a burst.
  bool due(uint32_t nowUs, uint32_t* dtUs = nullptr) {
    if (!started_) { started_ = true; next_ = nowUs + period_; last_ = nowUs; return false; }
    if ((int32_t)(nowUs - next_) < 0) return false;
    if (dtUs) *dtUs = nowUs - last_;
    last_ = nowUs;
    next_ += period_;
    if ((int32_t)(nowUs - next_) >= (int32_t)(2 * period_)) { next_ = nowUs + period_; ++overruns_; }
    return true;
  }
  uint32_t overruns() const { return overruns_; }

 private:
  uint32_t period_ = 1000000u, next_ = 0, last_ = 0, overruns_ = 0;
  bool started_ = false;
};

}  // namespace sf
