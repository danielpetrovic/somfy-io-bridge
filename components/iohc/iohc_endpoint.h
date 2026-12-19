#pragma once

#include <cstdint>
#include <optional>

namespace esphome {
namespace iohc {

// A device this bridge controls (a cover's motor, a light or an on/off
// receiver), as the 2W engine (IOHC::IOHCController2W) and the receive path
// (IOHCComponent::process_frame_()) see it: matched by its own io address,
// controlled over 2W while its Mode is Two-Way, and told about every
// authenticated report, failed command, battery level and reception level.
// Every entity with a device registers itself with
// IOHCComponent::register_endpoint() in its setup().
class IOHCEndpoint {
 public:
  virtual ~IOHCEndpoint() = default;

  // The frame was sent by this endpoint's configured device address
  // (motor_address); false without one.
  virtual bool motor_matches(const uint8_t *source) const = 0;
  // The "Commander" field of an overheard status answer is this endpoint's
  // own 1W remote address. Only covers act on overheard answers.
  virtual bool commander_matches(const uint8_t *commander) const { return false; }
  // The endpoint's Mode is Two-Way: the bridge controls it over 2W.
  virtual bool is_two_way() const = 0;
  // A low-power (battery) receiver: its 2W frames need the wake-up preamble.
  virtual bool low_power_2w() const = 0;
  // The entity's name for the log.
  virtual const char *endpoint_name() const = 0;

  // A Two-Way report (status poll reply or status update), authenticated
  // under this bridge's key. Closures are device space (0 open or full
  // brightness or on, 100 closed or off); nullopt when the report holds
  // none. `moving` is the engine's verdict.
  virtual void on_2w_report(std::optional<float> current_closure, std::optional<float> target_closure,
                            bool moving) = 0;
  // A Two-Way command did not get through. `resendable`: the device answered
  // none of the tries, or answered "session interrupted".
  virtual void on_2w_command_failed(bool was_stop, bool resendable) = 0;

  // A coarse battery level from a Two-Way status report (1 low, 2 normal,
  // 3 full, 0 no level).
  virtual bool has_battery_sensors() const { return false; }
  virtual void on_battery_level(uint8_t level) {}
  // Any frame sent by this endpoint's device address, decoded or not.
  virtual void update_last_rssi(float rssi_dbm) {}
  // An overheard (unauthenticated) status answer; see IOHCCover::on_status_heard().
  virtual void on_status_heard(float target_closure, bool target_valid, float current_closure, bool current_valid,
                               bool stopped, uint8_t status, bool commander_is_ours, float rssi_dbm, float afc_hz) {}
};

}  // namespace iohc
}  // namespace esphome
