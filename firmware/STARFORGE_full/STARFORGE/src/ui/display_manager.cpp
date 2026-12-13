#include <Arduino.h>

#include "../config/sf_config.h"
#include "display.h"

namespace sf {

static NullDisplay gNullDisplay;
static NullTouch gNullTouch;

bool DisplayManager::begin() {
#if SF_DISPLAY_DRIVER == SF_DISPLAY_NONE
  display_ = &gNullDisplay;
#else
#error "Display driver not implemented yet: identify the TPM408-2.8 controller first (docs/BRINGUP.md step 12)."
#endif
#if SF_TOUCH_DRIVER == SF_TOUCH_NONE
  touch_ = &gNullTouch;
#else
#error "Touch driver not implemented yet: identify the touch controller first (docs/BRINGUP.md step 12)."
#endif
  bool ok = display_->begin() && touch_->begin();
  Serial.printf("# display: %s\n# touch: %s\n", display_->name(), touch_->name());
  return ok;
}

void DisplayManager::render(const UiSnapshot& s) {
  if (display_ && display_->ready()) display_->render(s);
}

bool DisplayManager::pollTouch(TouchPoint& p) { return touch_ && touch_->read(p); }

}  // namespace sf
