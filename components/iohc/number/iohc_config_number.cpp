#include "iohc_config_number.h"
#include "esphome/core/log.h"
#include <cmath>

namespace esphome {
namespace iohc {

static const char *const TAG = "iohc.config_number";

void IOHCConfigNumber::setup() {
  switch (type_) {
    case ConfigNumberType::TRAVEL_TIME_OPEN:
      this->publish_state(static_cast<float>(cover_->get_travel_time_open()));
      break;
    case ConfigNumberType::TRAVEL_TIME_CLOSE:
      this->publish_state(static_cast<float>(cover_->get_travel_time_close()));
      break;
    case ConfigNumberType::STATUS_REFRESH_INTERVAL:
      // Minutes on the device page; kept in milliseconds.
      this->publish_state(device_->get_status_refresh_interval_ms() / 60000.0f);
      break;
    case ConfigNumberType::ON_DURATION:
      this->publish_state(light_->get_on_duration_ms() / 1000.0f);
      break;
    case ConfigNumberType::OFF_DURATION:
      this->publish_state(light_->get_off_duration_ms() / 1000.0f);
      break;
  }
}

void IOHCConfigNumber::control(float value) {
  switch (type_) {
    case ConfigNumberType::TRAVEL_TIME_OPEN:
      cover_->set_travel_time_open(static_cast<uint32_t>(value));
      break;
    case ConfigNumberType::TRAVEL_TIME_CLOSE:
      cover_->set_travel_time_close(static_cast<uint32_t>(value));
      break;
    case ConfigNumberType::STATUS_REFRESH_INTERVAL:
      // 0 is off; otherwise whole minutes (the number's step), at least 1.
      device_->set_status_refresh_interval_live(static_cast<uint32_t>(std::lround(value)) * 60000UL);
      break;
    case ConfigNumberType::ON_DURATION:
      light_->set_on_duration_live(static_cast<uint32_t>(std::lround(value * 1000.0f)));
      break;
    case ConfigNumberType::OFF_DURATION:
      light_->set_off_duration_live(static_cast<uint32_t>(std::lround(value * 1000.0f)));
      break;
  }
  this->publish_state(value);
}

void IOHCConfigNumber::dump_config() {
  const char *name = type_ == ConfigNumberType::TRAVEL_TIME_OPEN          ? "Somfy IOHC Travel Time Open Number"
                     : type_ == ConfigNumberType::TRAVEL_TIME_CLOSE       ? "Somfy IOHC Travel Time Close Number"
                     : type_ == ConfigNumberType::STATUS_REFRESH_INTERVAL ? "Somfy IOHC Status Refresh Interval Number"
                     : type_ == ConfigNumberType::ON_DURATION             ? "Somfy IOHC On Duration Number"
                                                                          : "Somfy IOHC Off Duration Number";
  LOG_NUMBER("", name, this);
}

}  // namespace iohc
}  // namespace esphome
