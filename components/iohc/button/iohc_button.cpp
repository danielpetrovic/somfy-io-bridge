#include "iohc_button.h"
#include "esphome/core/log.h"

namespace esphome {
namespace iohc {

static const char *const TAG = "iohc.button";

void IOHCPairButton::press_action() {
  const char *name = type_ == IOHC::RemoteButton::Prog            ? "Prog"
                      : type_ == IOHC::RemoteButton::Add          ? "Add"
                      : type_ == IOHC::RemoteButton::Pair          ? "Pair"
                      : type_ == IOHC::RemoteButton::Remove        ? "Remove"
                      : type_ == IOHC::RemoteButton::Vent          ? "My"
                      : type_ == IOHC::RemoteButton::Identify      ? "Identify"
                      : type_ == IOHC::RemoteButton::StartIdentify ? "Start Identify"
                      : type_ == IOHC::RemoteButton::StopIdentify  ? "Stop Identify"
                      : type_ == IOHC::RemoteButton::SetMy         ? "Set My"
                                                                    : "Prog (2W)";
  ESP_LOGI(TAG, "%s pressed - transmitting %s", LOG_STR_ARG(this->get_log_name()), name);
  // The device decides what the press does (IOHCDevice::press_button()): Prog2W
  // pairs over 2W, a cover's My recalls its favorite, every other button is
  // the 1W remote command of the same name. Prog (1W) resolves to Add or
  // Remove internally (see IOHCRemote1W::cmd()'s RemoteButton::Prog case) -
  // the actual command sent is logged there, not here.
  device_->press_button(type_);
}

void IOHCPairButton::dump_config() { ESP_LOGCONFIG(TAG, "Somfy IOHC Pair Button '%s'", LOG_STR_ARG(this->get_log_name())); }

}  // namespace iohc
}  // namespace esphome
