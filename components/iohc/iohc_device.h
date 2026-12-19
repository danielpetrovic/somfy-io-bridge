#pragma once

#include "iohc_endpoint.h"
#include "iohc_remote1w.h"
#include "esphome/components/sensor/sensor.h"

namespace esphome {
namespace iohc {

// An entity with its own io device (a cover, a light, an on/off receiver), as
// its helper entities see it: the Mode select switches it between One-Way and
// Two-Way, the buttons press Program (1W), Program (2W), Identify and so on,
// and the RSSI sensor is handed to it. The 2W engine sees the same object as
// an IOHCEndpoint.
class IOHCDevice : public IOHCEndpoint {
 public:
  // Mode select: true is Two-Way (2W under this bridge's key), false is
  // One-Way (this bridge's own 1W remote identity).
  virtual void set_two_way(bool two_way) = 0;
  // A helper button: Prog2W pairs over 2W, every other button is the 1W
  // remote command of the same name; a cover also handles My.
  virtual void press_button(IOHC::RemoteButton button) = 0;
  virtual void set_last_rssi_sensor(sensor::Sensor *s) = 0;
  // Status Refresh Interval (2W) number: Two-Way reads the device's status
  // whenever it has reported none for this long (0 = off). The YAML
  // status_refresh_interval applies until the number is changed; that value
  // is kept in the device's own NVS namespace and wins from then on.
  virtual uint32_t get_status_refresh_interval_ms() const = 0;
  virtual void set_status_refresh_interval_live(uint32_t ms) = 0;
};

// A cover's own settings entities (Tilt Support, Invert Direction, Travel
// Time Open/Close (1W)). An interface, so the switch and number platforms
// build without the cover platform's headers (a config may have no cover).
class IOHCCoverSettings {
 public:
  virtual ~IOHCCoverSettings() = default;
  virtual bool get_my_pattern_extended() const = 0;
  virtual void set_my_pattern_extended(bool extended) = 0;
  virtual bool get_invert() const = 0;
  virtual void set_invert(bool invert) = 0;
  virtual uint32_t get_travel_time_open() const = 0;
  virtual void set_travel_time_open(uint32_t seconds) = 0;
  virtual uint32_t get_travel_time_close() const = 0;
  virtual void set_travel_time_close(uint32_t seconds) = 0;
};

// A light's One-Way settings entities (On Duration (1W), Off Duration (1W),
// Set Position (1W)), an interface for the same reason.
class IOHCFadeSettings {
 public:
  virtual ~IOHCFadeSettings() = default;
  virtual uint32_t get_on_duration_ms() const = 0;
  virtual void set_on_duration_live(uint32_t ms) = 0;
  virtual uint32_t get_off_duration_ms() const = 0;
  virtual void set_off_duration_live(uint32_t ms) = 0;
  virtual bool get_slider_frame() const = 0;
  virtual void set_slider_frame_live(bool frame) = 0;
};

}  // namespace iohc
}  // namespace esphome
