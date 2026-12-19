#pragma once

#include "esphome/core/component.h"
#include "esphome/components/select/select.h"
#include "../iohc_device.h"

namespace esphome {
namespace iohc {

// A light's Set Position (1W) select: how a One-Way brightness reaches the
// light (laberning's set_position): "Timed" (on or off towards the value,
// then one stop when the estimate reaches it) or "Frame" (one position frame
// carrying the value). Both need the light's On/Off Duration (1W).
class IOHCSetPositionSelect : public select::Select, public Component {
 public:
  void setup() override;
  void dump_config() override;
  // After the light's own setup(), which loads the saved value.
  float get_setup_priority() const override { return setup_priority::PROCESSOR; }
  void set_light(IOHCFadeSettings *light) { light_ = light; }

 protected:
  void control(size_t index) override;
  IOHCFadeSettings *light_{};
};

}  // namespace iohc
}  // namespace esphome
