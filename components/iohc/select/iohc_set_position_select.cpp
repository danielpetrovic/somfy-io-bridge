#include "iohc_set_position_select.h"
#include "esphome/core/log.h"

namespace esphome {
namespace iohc {

static const char *const TAG = "iohc.set_position_select";

// SET_POSITION_OPTIONS (select/__init__.py) is ["Timed", "Frame"].
void IOHCSetPositionSelect::setup() { this->publish_state(light_->get_slider_frame() ? 1 : 0); }

void IOHCSetPositionSelect::control(size_t index) {
  light_->set_slider_frame_live(index == 1);
  this->publish_state(index);
}

void IOHCSetPositionSelect::dump_config() { LOG_SELECT("", "Somfy IOHC Set Position Select", this); }

}  // namespace iohc
}  // namespace esphome
