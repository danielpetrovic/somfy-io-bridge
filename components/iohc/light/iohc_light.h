/*
   Portions of this file are ported from laberning/home_io_control
   (https://github.com/laberning/home_io_control), MIT License,
   Copyright (c) 2026-present Lars Berning and other contributors.
   See LICENSES/MIT-home_io_control.txt.
   LightWriteGate is ported from its platform_light.h unchanged; IOHCLight
   combines its IOHomeLight (two-way) and IOHomeOneWayLight (one-way) behind
   this bridge's Mode select.
 */

#pragma once

#include <optional>
#include <string>
#include <utility>

#include "esphome/core/component.h"
#include "esphome/components/light/light_output.h"
#include "esphome/components/light/light_state.h"
#include "esphome/components/sensor/sensor.h"
#include "../iohc.h"
#include "../iohc_device.h"
#include "../iohc_oneway_travel.h"
#include "../iohc_remote1w.h"
#include <Preferences.h>

namespace esphome {
namespace iohc {

// What a light output published on its LightState: the values it expects to
// come back as a write.
struct LightReading {
  bool on{false};
  std::optional<float> brightness;  // 0.0-1.0; nullopt for an on/off light
};

// Whether a write_state() with these values is the echo of a published reading.
inline bool is_light_echo(const LightReading &published, bool on, float brightness) {
  if (published.on != on)
    return false;
  return !on || !published.brightness.has_value() || *published.brightness == brightness;
}

// The on/off and brightness a LightState shows (its remote values), as the gate last saw them.
struct LightShown {
  bool on{false};
  float brightness{1.0F};
};

// Whether a call has set values on the LightState that its write has not yet handed to the output.
inline bool is_value_waiting(const std::optional<LightShown> &seen, bool on, float brightness) {
  return seen.has_value() && (seen->on != on || seen->brightness != brightness);
}

// The one rule for what a light output does with the writes ESPHome makes on
// its LightState: a write is a radio command, so a published reading must
// never be sent back, a user value must always be sent, and a transition must
// send only its end. The echo is recognised by the values it carries, not by
// a flag. A reading that arrives while a user value still waits for its
// write is dropped, so the value is sent; the next reading is shown.
class LightWriteGate {
 public:
  // Show a device's light state on its LightState, expecting the write that
  // follows. Instant, whatever the light's default_transition_length; nothing
  // while a transition runs or a user value waits to be written.
  void publish(light::LightState *state, bool on, std::optional<float> brightness) {
    if (state->is_transformer_active())
      return;
    if (is_value_waiting(this->seen_, state->remote_values.is_on(), state->remote_values.get_brightness()))
      return;
    if (state->current_values.is_on() == on && state->remote_values.is_on() == on &&
        (!brightness.has_value() || (state->current_values.get_brightness() == *brightness &&
                                     state->remote_values.get_brightness() == *brightness))) {
      this->see_(state);
      return;
    }
    this->expected_echo_ = LightReading{on, brightness};
    auto call = state->make_call();
    call.set_state(on);
    if (brightness.has_value())
      call.set_brightness(*brightness);
    // Instant: a transition would fade the reading in and send its end to the device as a command.
    call.set_transition_length(0);
    call.set_save(false);
    call.perform();
    this->see_(state);
  }
  // Swallow the next write whatever it says: ESPHome applies its restore_mode
  // through a real write_state() right after setup_state(), which would
  // switch the device at every reboot.
  void swallow_boot_write() { this->boot_write_pending_ = true; }
  // Whether the write_state() being made goes to the device; call it first in
  // write_state(). False while a transition runs, once for the boot write,
  // and for the write that echoes the published reading.
  bool should_send(light::LightState *state) {
    this->see_(state);
    const std::optional<LightReading> echo = std::exchange(this->expected_echo_, std::nullopt);
    if (state->is_transformer_active())
      return false;
    if (std::exchange(this->boot_write_pending_, false))
      return false;
    return !echo.has_value() ||
           !is_light_echo(*echo, state->current_values.is_on(), state->current_values.get_brightness());
  }

 private:
  void see_(const light::LightState *state) {
    this->seen_ = LightShown{state->remote_values.is_on(), state->remote_values.get_brightness()};
  }
  std::optional<LightShown> seen_;
  std::optional<LightReading> expected_echo_;
  bool boot_write_pending_{false};
};

// An io light receiver (a dimmer or an on/off light), one entity for both
// modes:
// - Two-Way (laberning's IOHomeLight): on/off or a brightness is one 2W
//   position command under this bridge's key (0 = full brightness, 100 =
//   off, the cover's scale), and the light shows the level the device
//   reports once it has settled.
// - One-Way (laberning's IOHomeOneWayLight, ADR 0128): on is the 1W open
//   command and off is close. Without fade times the light is on/off only and
//   a slider value goes to its nearer end. With on_duration/off_duration the
//   light shows an estimated level that follows the device's own fade, and a
//   slider value is either an on or off with one timed stop when the estimate
//   reaches it (set_position: timed, the default) or one position frame
//   (set_position: frame). Nothing is persisted: after a boot it shows off.
class IOHCLight : public light::LightOutput, public Component, public IOHCDevice, public IOHCFadeSettings {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  light::LightTraits get_traits() override;
  void setup_state(light::LightState *state) override {
    this->state_ = state;
    this->gate_.swallow_boot_write();
  }
  void write_state(light::LightState *state) override;

  void set_parent(IOHCComponent *parent) { parent_ = parent; }
  void set_type(uint8_t type) { type_ = type; }
  void set_manufacturer(uint8_t manufacturer) { manufacturer_ = manufacturer; }
  void set_fixed_node(const std::string &node_hex) { fixed_node_hex_ = node_hex; }
  void set_fixed_key(const std::string &key_hex) { fixed_key_hex_ = key_hex; }
  void set_nvs_key(const std::string &key) { nvs_key_ = key; }
  void set_motor_address(const std::string &motor_address_hex);
  void set_low_power_2w(bool low_power) { low_power_2w_ = low_power; }
  // The YAML values, used until the entities (Status Refresh Interval (2W),
  // On Duration (1W), Off Duration (1W), Set Position (1W)) are changed;
  // a changed value is kept in this light's NVS namespace (see setup()).
  void set_status_refresh_interval_ms(uint32_t ms) { status_refresh_interval_ms_ = ms; }
  void set_dimmable(bool dimmable) { dimmable_ = dimmable; }
  void set_fade_durations(uint32_t on_ms, uint32_t off_ms) {
    on_ms_ = on_ms;
    off_ms_ = off_ms;
  }
  void set_slider_frame(bool frame) { slider_frame_ = frame; }

  uint32_t get_status_refresh_interval_ms() const override { return status_refresh_interval_ms_; }
  void set_status_refresh_interval_live(uint32_t ms) override;
  // IOHCFadeSettings
  uint32_t get_on_duration_ms() const override { return on_ms_; }
  uint32_t get_off_duration_ms() const override { return off_ms_; }
  void set_on_duration_live(uint32_t ms) override;
  void set_off_duration_live(uint32_t ms) override;
  bool get_slider_frame() const override { return slider_frame_; }
  void set_slider_frame_live(bool frame) override;

  // IOHCEndpoint
  bool motor_matches(const uint8_t *source) const override;
  bool is_two_way() const override { return two_way_; }
  bool low_power_2w() const override { return low_power_2w_; }
  const char *endpoint_name() const override;
  void on_2w_report(std::optional<float> current_closure, std::optional<float> target_closure, bool moving) override;
  void on_2w_command_failed(bool was_stop, bool resendable) override;
  void update_last_rssi(float rssi_dbm) override;

  // IOHCDevice
  void set_two_way(bool two_way) override;
  void press_button(IOHC::RemoteButton button) override;
  void set_last_rssi_sensor(sensor::Sensor *s) override { last_rssi_sensor_ = s; }

 protected:
  static constexpr const char *STOP_TIMEOUT = "oneway_light_stop";

  // The level the LightState asks for: brightness (linear, never the
  // gamma-corrected value: the device has its own dimming curve), or 1/0.
  float requested_level_(light::LightState *state) const;
  void write_two_way_(float level);
  void write_one_way_(float level);
  // One-Way: send what a slider plan asks for; a timed value's stop is armed
  // once its command has gone out (sent_()).
  void send_plan_(const oneway::SliderPlan &plan, float level);
  // One-Way: send one 1W command, then (deferred, as laberning's report of a
  // command that reached the radio) show what it asked for.
  void send_oneway_(IOHC::RemoteButton button, int open_percent = -1);
  void sent_(IOHC::RemoteButton button, int open_percent);
  void cancel_stop_();
  // The fade times and slider way into the estimate's rates: both durations
  // above 0 give the light a level estimate, otherwise it is on/off in
  // One-Way (a slider value goes to its nearer end).
  void apply_fade_();
  void show_(float level);
  void publish_estimate_(uint32_t now);

  IOHCComponent *parent_{};
  IOHC::IOHCRemote1W remote_;
  uint8_t type_{6};
  uint8_t manufacturer_{2};
  std::string fixed_node_hex_;
  std::string fixed_key_hex_;
  std::string nvs_key_;
  IOHC::address motor_address_{};
  bool has_motor_address_{false};
  bool low_power_2w_{false};
  uint32_t status_refresh_interval_ms_{0};
  bool dimmable_{false};
  bool two_way_{false};
  sensor::Sensor *last_rssi_sensor_{nullptr};
  light::LightState *state_{nullptr};
  LightWriteGate gate_;
  ::Preferences prefs_;
  std::string prefs_namespace_;

  // One-Way estimate (laberning's OneWayTravel) and slider.
  uint32_t on_ms_{0};
  uint32_t off_ms_{0};
  bool slider_frame_{false};
  bool has_fade_{false};
  oneway::TravelRates rates_;
  oneway::TravelEstimate estimate_;
  oneway::TravelDirection published_direction_{oneway::TravelDirection::IDLE};
  uint32_t last_publish_ms_{0};
  oneway::SliderWay slider_way_{oneway::SliderWay::TIMED};
  // A timed value whose command has not gone out yet: the level asked for and
  // the way the command runs.
  struct PendingValue {
    float target{0.0F};
    bool rising{false};
  };
  std::optional<PendingValue> pending_value_;
};

}  // namespace iohc
}  // namespace esphome
