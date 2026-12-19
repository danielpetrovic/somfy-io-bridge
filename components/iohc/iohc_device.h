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
};

}  // namespace iohc
}  // namespace esphome
