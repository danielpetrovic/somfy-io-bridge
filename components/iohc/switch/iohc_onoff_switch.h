/*
   Portions of this file are ported from laberning/home_io_control
   (https://github.com/laberning/home_io_control), MIT License,
   Copyright (c) 2026-present Lars Berning and other contributors.
   See LICENSES/MIT-home_io_control.txt.
   Two-Way follows its IOHomeSwitch (platform_switch.cpp).
 */

#pragma once

#include <optional>
#include <string>

#include "esphome/core/component.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/sensor/sensor.h"
#include "../iohc.h"
#include "../iohc_device.h"
#include "../iohc_remote1w.h"
#include <Preferences.h>

namespace esphome {
namespace iohc {

// An io on/off receiver (for example a Somfy Izymo io on/off receiver), a
// Home Assistant switch with the same Mode select as a cover:
// - Two-Way (laberning's IOHomeSwitch): on and off are one 2W position
//   command each (0 on, 100 off, the cover's scale), and the switch shows
//   the state the device reports once it has settled (on below 50).
// - One-Way: on is the 1W open command and off is close, the same 0/100
//   ends; the switch shows what was sent (an assumed state).
class IOHCOnOffSwitch : public switch_::Switch, public Component, public IOHCDevice {
 public:
  void setup() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }
  // Both modes: Home Assistant keeps on and off usable whatever the switch
  // shows (One-Way never hears back; Two-Way shows the state at the next read).
  bool assumed_state() override { return true; }

  void set_parent(IOHCComponent *parent) { parent_ = parent; }
  void set_type(uint8_t type) { type_ = type; }
  void set_manufacturer(uint8_t manufacturer) { manufacturer_ = manufacturer; }
  void set_fixed_node(const std::string &node_hex) { fixed_node_hex_ = node_hex; }
  void set_fixed_key(const std::string &key_hex) { fixed_key_hex_ = key_hex; }
  void set_nvs_key(const std::string &key) { nvs_key_ = key; }
  void set_motor_address(const std::string &motor_address_hex);
  void set_low_power_2w(bool low_power) { low_power_2w_ = low_power; }
  // The YAML value, used until the Status Refresh Interval (2W) number is changed.
  void set_status_refresh_interval_ms(uint32_t ms) { status_refresh_interval_ms_ = ms; }
  uint32_t get_status_refresh_interval_ms() const override { return status_refresh_interval_ms_; }
  void set_status_refresh_interval_live(uint32_t ms) override;

  // IOHCEndpoint
  bool motor_matches(const uint8_t *source) const override;
  bool is_two_way() const override { return two_way_; }
  bool low_power_2w() const override { return low_power_2w_; }
  const char *endpoint_name() const override { return LOG_STR_ARG(this->get_log_name()); }
  void on_2w_report(std::optional<float> current_closure, std::optional<float> target_closure, bool moving) override;
  void on_2w_command_failed(bool was_stop, bool resendable) override;
  void update_last_rssi(float rssi_dbm) override;

  // IOHCDevice
  void set_two_way(bool two_way) override;
  void press_button(IOHC::RemoteButton button) override;
  void set_last_rssi_sensor(sensor::Sensor *s) override { last_rssi_sensor_ = s; }

 protected:
  void write_state(bool state) override;

  IOHCComponent *parent_{};
  IOHC::IOHCRemote1W remote_;
  uint8_t type_{15};
  uint8_t manufacturer_{2};
  std::string fixed_node_hex_;
  std::string fixed_key_hex_;
  std::string nvs_key_;
  IOHC::address motor_address_{};
  bool has_motor_address_{false};
  bool low_power_2w_{false};
  uint32_t status_refresh_interval_ms_{0};
  bool two_way_{false};
  sensor::Sensor *last_rssi_sensor_{nullptr};
  ::Preferences prefs_;
  std::string prefs_namespace_;
};

}  // namespace iohc
}  // namespace esphome
