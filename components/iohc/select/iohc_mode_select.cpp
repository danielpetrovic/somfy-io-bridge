#include "iohc_mode_select.h"
#include "esphome/core/log.h"

namespace esphome {
namespace iohc {

static const char *const TAG = "iohc.mode_select";

// MODE_OPTIONS (select/__init__.py) is ["One-Way", "Two-Way"]: index 1 is
// Two-Way. The device maps it to its own mode (a cover keeps the numeric
// values of IOHCCover::Mode, see IOHCCover::set_two_way()); by the time this
// runs, the device's own setup() (which this select depends on, see
// get_setup_priority()) has already loaded and migrated its saved mode.
void IOHCModeSelect::setup() { this->publish_state(device_->is_two_way() ? 1 : 0); }

void IOHCModeSelect::control(size_t index) {
  device_->set_two_way(index == 1);
  this->publish_state(index);
}

void IOHCModeSelect::dump_config() { LOG_SELECT("", "Somfy IOHC Mode Select", this); }

}  // namespace iohc
}  // namespace esphome
