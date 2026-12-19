#pragma once

#include "esphome/core/component.h"
#include "esphome/components/select/select.h"
#include "../iohc_device.h"

namespace esphome {
namespace iohc {

class IOHCModeSelect : public select::Select, public Component {
 public:
  void setup() override;
  void dump_config() override;
  // Runs after the device's own setup() (DATA priority) so the device has
  // already loaded its persisted mode from Preferences before this reads it.
  float get_setup_priority() const override { return setup_priority::PROCESSOR; }

  void set_device(IOHCDevice *device) { device_ = device; }

 protected:
  void control(size_t index) override;

  IOHCDevice *device_{};
};

}  // namespace iohc
}  // namespace esphome
