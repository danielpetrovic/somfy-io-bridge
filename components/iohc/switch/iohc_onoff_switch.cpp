/*
   Portions of this file are ported from laberning/home_io_control
   (https://github.com/laberning/home_io_control), MIT License,
   Copyright (c) 2026-present Lars Berning and other contributors.
   See LICENSES/MIT-home_io_control.txt.
 */

#include "iohc_onoff_switch.h"
#include "esphome/core/log.h"
#include "../iohcCryptoHelpers.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>

namespace esphome {
namespace iohc {

static const char *const TAG = "iohc.onoff_switch";

// laberning's BINARY_ENTITY_ON_POSITION / _OFF_POSITION and the threshold
// below which a reported position reads as on.
static constexpr int ON_POSITION = 0;
static constexpr int OFF_POSITION = 100;
static constexpr float ON_POSITION_THRESHOLD = 50.0F;
// Saved Mode values: the cover's numbers, so One-Way is 0 and Two-Way 2.
static constexpr uint8_t MODE_ONE_WAY = 0;
static constexpr uint8_t MODE_TWO_WAY = 2;

static std::string switch_nvs_namespace_for(const std::string &nvs_key) {
  size_t h = std::hash<std::string>{}(nvs_key);
  char buf[11];
  snprintf(buf, sizeof(buf), "is%08x", static_cast<unsigned>(h));
  return std::string(buf);
}

void IOHCOnOffSwitch::setup() {
  remote_.set_type(type_);
  remote_.set_manufacturer(manufacturer_);
  remote_.begin(IOHC::iohcRadio::getInstance(), this->nvs_key_, fixed_node_hex_, fixed_key_hex_);

  prefs_namespace_ = switch_nvs_namespace_for(this->nvs_key_);
  prefs_.begin(prefs_namespace_.c_str(), false);
  two_way_ = prefs_.getUChar("mode", MODE_ONE_WAY) == MODE_TWO_WAY;
  status_refresh_interval_ms_ = prefs_.getUInt("refresh_ms", status_refresh_interval_ms_);

  // Nothing is switched at boot: Two-Way reads the device's state, One-Way
  // shows nothing until the first command.
  parent_->register_endpoint(this);
  if (has_motor_address_)
    parent_->controller2w().register_device(motor_address_, this, low_power_2w_, status_refresh_interval_ms_);
}

void IOHCOnOffSwitch::set_motor_address(const std::string &motor_address_hex) {
  if (motor_address_hex.empty())
    return;
  hexStringToBytes(motor_address_hex, motor_address_);
  has_motor_address_ = true;
}

bool IOHCOnOffSwitch::motor_matches(const uint8_t *source) const {
  return has_motor_address_ && memcmp(motor_address_, source, sizeof(IOHC::address)) == 0;
}

void IOHCOnOffSwitch::update_last_rssi(float rssi_dbm) {
  if (std::isnan(rssi_dbm))
    return;
  if (last_rssi_sensor_ != nullptr)
    last_rssi_sensor_->publish_state(rssi_dbm);
}

void IOHCOnOffSwitch::write_state(bool state) {
  if (two_way_) {
    if (!has_motor_address_) {
      ESP_LOGW(TAG, "%s: Two-Way mode selected but this switch has no motor_address configured - refusing",
               endpoint_name());
      return;
    }
    // laberning's set_switch_state(): the transport-level 0/100. The state
    // shows once the device reports it.
    const int position = state ? ON_POSITION : OFF_POSITION;
    ESP_LOGI(TAG, "%s: Two-Way %s", endpoint_name(), state ? "on" : "off");
    parent_->controller2w().send_command(motor_address_, low_power_2w_, static_cast<uint8_t>(position * 2), 0x00,
                                         this);
    return;
  }
  // One-Way: on is open and off is close, the same 0/100 ends.
  remote_.cmd(state ? IOHC::RemoteButton::Open : IOHC::RemoteButton::Close);
  this->publish_state(state);
}

void IOHCOnOffSwitch::on_2w_report(std::optional<float> current_closure, std::optional<float> target_closure,
                                   bool moving) {
  // Only a settled report with a position (laberning's
  // is_settled_with_position()), and only while the switch is in Two-Way.
  if (!two_way_ || moving || !current_closure.has_value())
    return;
  this->publish_state(*current_closure < ON_POSITION_THRESHOLD);
}

void IOHCOnOffSwitch::on_2w_command_failed(bool was_stop, bool resendable) {
  // The status read the engine schedules after a failure shows the real state.
  ESP_LOGD(TAG, "%s: Two-Way command not carried out", endpoint_name());
}

void IOHCOnOffSwitch::set_status_refresh_interval_live(uint32_t ms) {
  status_refresh_interval_ms_ = ms;
  prefs_.putUInt("refresh_ms", ms);
  if (has_motor_address_)
    parent_->controller2w().set_refresh_interval(motor_address_, ms);
}

void IOHCOnOffSwitch::set_two_way(bool two_way) {
  two_way_ = two_way;
  prefs_.putUChar("mode", two_way ? MODE_TWO_WAY : MODE_ONE_WAY);
}

void IOHCOnOffSwitch::press_button(IOHC::RemoteButton button) {
  if (button != IOHC::RemoteButton::Prog2W) {
    remote_.cmd(button);
    return;
  }
  // laberning's two pairing routes, as on the cover: by address when the
  // switch declares one, else Discover & Pair.
  if (has_motor_address_) {
    char hex[7];
    snprintf(hex, sizeof(hex), "%02x%02x%02x", motor_address_[0], motor_address_[1], motor_address_[2]);
    ESP_LOGI(TAG, "%s: Program (2W) pairs device %s by its address; its pairing window must be open",
             endpoint_name(), hex);
    parent_->controller2w().pair_device(hex);
    return;
  }
  ESP_LOGI(TAG, "%s: Program (2W) without a motor_address: searching (Discover & Pair)", endpoint_name());
  parent_->controller2w().discover_and_pair();
}

void IOHCOnOffSwitch::dump_config() {
  LOG_SWITCH("", "Somfy IOHC On/Off Switch", this);
  ESP_LOGCONFIG(TAG, "  Paired (1W): %s", remote_.is_paired() ? "yes" : "no");
  ESP_LOGCONFIG(TAG, "  Mode: %s", two_way_ ? "Two-Way" : "One-Way");
}

}  // namespace iohc
}  // namespace esphome
