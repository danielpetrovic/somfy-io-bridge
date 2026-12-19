#pragma once

#include "esphome/core/component.h"
#include "esphome/components/number/number.h"
#include "../iohc_device.h"

namespace esphome {
namespace iohc {

// Which per-device setting this number instance controls - same
// one-class-many-types dispatch pattern as IOHCConfigSwitch/RemoteButton:
// a cover's travel times, any device's Status Refresh Interval (2W), a
// light's One-Way fade times.
enum class ConfigNumberType : uint8_t {
  TRAVEL_TIME_OPEN,
  TRAVEL_TIME_CLOSE,
  STATUS_REFRESH_INTERVAL,
  ON_DURATION,
  OFF_DURATION,
};

class IOHCConfigNumber : public number::Number, public Component {
 public:
  void setup() override;
  void dump_config() override;
  // Runs after the device's own setup() (DATA priority) so the device has
  // already loaded its persisted state from Preferences before this reads
  // it - same ordering as IOHCConfigSwitch.
  float get_setup_priority() const override { return setup_priority::PROCESSOR; }
  void set_cover(IOHCCoverSettings *cover) { cover_ = cover; }
  void set_device(IOHCDevice *device) { device_ = device; }
  void set_light(IOHCFadeSettings *light) { light_ = light; }
  void set_number_type(ConfigNumberType type) { type_ = type; }

 protected:
  void control(float value) override;
  IOHCCoverSettings *cover_{};
  IOHCDevice *device_{};
  IOHCFadeSettings *light_{};
  ConfigNumberType type_{ConfigNumberType::TRAVEL_TIME_OPEN};
};

}  // namespace iohc
}  // namespace esphome
