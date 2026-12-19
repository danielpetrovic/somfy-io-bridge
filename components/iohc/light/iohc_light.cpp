/*
   Portions of this file are ported from laberning/home_io_control
   (https://github.com/laberning/home_io_control), MIT License,
   Copyright (c) 2026-present Lars Berning and other contributors.
   See LICENSES/MIT-home_io_control.txt.
   Two-Way follows its platform_light.cpp, One-Way its IOHomeOneWayLight and
   OneWaySlider (platform_oneway_entities.cpp).
 */

#include "iohc_light.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "../iohcCryptoHelpers.h"
#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstring>
#include <functional>

namespace esphome {
namespace iohc {

static const char *const TAG = "iohc.light";

// The 0-100 position below which an on/off light reads as on (laberning's
// BINARY_ENTITY_ON_POSITION_THRESHOLD).
static constexpr float BINARY_ON_POSITION_THRESHOLD = 50.0F;
// Saved Mode values: the cover's numbers, so One-Way is 0 and Two-Way 2.
static constexpr uint8_t MODE_ONE_WAY = 0;
static constexpr uint8_t MODE_TWO_WAY = 2;

// ESP32 NVS namespace names are capped at 15 chars: hash the nvs_key down to
// a short, fixed one, as the cover does (with its own prefix).
static std::string light_nvs_namespace_for(const std::string &nvs_key) {
  size_t h = std::hash<std::string>{}(nvs_key);
  char buf[11];
  snprintf(buf, sizeof(buf), "il%08x", static_cast<unsigned>(h));
  return std::string(buf);
}

void IOHCLight::setup() {
  remote_.set_type(type_);
  remote_.set_manufacturer(manufacturer_);
  remote_.begin(IOHC::iohcRadio::getInstance(), this->nvs_key_, fixed_node_hex_, fixed_key_hex_);

  prefs_namespace_ = light_nvs_namespace_for(this->nvs_key_);
  prefs_.begin(prefs_namespace_.c_str(), false);
  two_way_ = prefs_.getUChar("mode", MODE_ONE_WAY) == MODE_TWO_WAY;
  // An entity's saved value, once it has been changed; until then the YAML value.
  status_refresh_interval_ms_ = prefs_.getUInt("refresh_ms", status_refresh_interval_ms_);
  on_ms_ = prefs_.getUInt("on_ms", on_ms_);
  off_ms_ = prefs_.getUInt("off_ms", off_ms_);
  slider_frame_ = prefs_.getBool("frame", slider_frame_);
  // One-Way with fade times: off at boot, like ESPHome's light.
  estimate_ = {0.0F, 0.0F, millis()};
  apply_fade_();

  parent_->register_endpoint(this);
  // Two-Way: the device's level is read after boot (and refreshed at rest
  // when status_refresh_interval is set).
  if (has_motor_address_)
    parent_->controller2w().register_device(motor_address_, this, low_power_2w_, status_refresh_interval_ms_);
}

void IOHCLight::set_motor_address(const std::string &motor_address_hex) {
  if (motor_address_hex.empty())
    return;
  hexStringToBytes(motor_address_hex, motor_address_);
  has_motor_address_ = true;
}

bool IOHCLight::motor_matches(const uint8_t *source) const {
  return has_motor_address_ && memcmp(motor_address_, source, sizeof(IOHC::address)) == 0;
}

const char *IOHCLight::endpoint_name() const {
  return state_ != nullptr ? LOG_STR_ARG(state_->get_log_name()) : "light";
}

void IOHCLight::update_last_rssi(float rssi_dbm) {
  // NAN: the frame's level was not taken (see iohcRadio::rssi_latched_).
  if (std::isnan(rssi_dbm))
    return;
  if (last_rssi_sensor_ != nullptr)
    last_rssi_sensor_->publish_state(rssi_dbm);
}

light::LightTraits IOHCLight::get_traits() {
  auto traits = light::LightTraits();
  traits.set_supported_color_modes({dimmable_ ? light::ColorMode::BRIGHTNESS : light::ColorMode::ON_OFF});
  return traits;
}

float IOHCLight::requested_level_(light::LightState *state) const {
  if (dimmable_) {
    // Deliberately current_values.as_brightness(), not the gamma-corrected
    // value: HA's 50% must reach the device as 50%, the device has its own
    // dimming curve (laberning found 50% arriving as ~15% otherwise).
    float brightness = 0.0F;
    state->current_values.as_brightness(&brightness);
    return brightness;
  }
  bool on = false;
  state->current_values_as_binary(&on);
  return on ? 1.0F : 0.0F;
}

void IOHCLight::write_state(light::LightState *state) {
  if (!gate_.should_send(state))
    return;
  const float level = requested_level_(state);
  if (two_way_) {
    write_two_way_(level);
  } else {
    write_one_way_(level);
  }
}

// --- Two-Way ---

void IOHCLight::write_two_way_(float level) {
  if (!has_motor_address_) {
    ESP_LOGW(TAG, "%s: Two-Way mode selected but this light has no motor_address configured - refusing",
             endpoint_name());
    return;
  }
  // HA brightness 0.0-1.0 to the io position 0-100, rounded: 0 is full
  // brightness and 100 is off, the cover's scale; an on/off light sends the
  // two ends.
  const int closure = std::clamp(static_cast<int>(std::lround((1.0F - level) * 100.0F)), 0, 100);
  ESP_LOGI(TAG, "%s: Two-Way %s", endpoint_name(),
           closure == 100 ? "off" : (closure == 0 ? "on" : "brightness"));
  parent_->controller2w().send_command(motor_address_, low_power_2w_, static_cast<uint8_t>(closure * 2), 0x00, this);
}

void IOHCLight::on_2w_report(std::optional<float> current_closure, std::optional<float> target_closure, bool moving) {
  // Only a settled report with a position is shown (laberning's
  // is_settled_with_position()), and only while the light is in Two-Way.
  if (!two_way_ || state_ == nullptr || moving || !current_closure.has_value())
    return;
  const float closure = std::clamp(std::round(*current_closure), 0.0F, 100.0F);
  if (dimmable_) {
    const float brightness = 1.0F - closure / 100.0F;
    gate_.publish(state_, brightness > 0.0F, brightness);
    return;
  }
  gate_.publish(state_, closure < BINARY_ON_POSITION_THRESHOLD, std::nullopt);
}

void IOHCLight::on_2w_command_failed(bool was_stop, bool resendable) {
  // The light keeps showing what was asked; the status read the engine
  // schedules after a failure shows what the device really does.
  ESP_LOGD(TAG, "%s: Two-Way command not carried out", endpoint_name());
}

// --- One-Way ---

void IOHCLight::write_one_way_(float level) {
  cancel_stop_();
  pending_value_.reset();
  if (!has_fade_) {
    // No fade times: only the ends can be sent.
    send_oneway_(level >= oneway::NEARER_END_LEVEL ? IOHC::RemoteButton::Open : IOHC::RemoteButton::Close);
    return;
  }
  send_plan_(oneway::plan_slider(estimate_, rates_, millis(), level, slider_way_), level);
}

void IOHCLight::send_plan_(const oneway::SliderPlan &plan, float level) {
  using Send = oneway::SliderPlan::Send;
  switch (plan.send) {
    case Send::OPEN:
    case Send::CLOSE:
      // The stop is armed once this command has gone out, and timed from the
      // estimate then, when the fade has begun.
      if (plan.stop_after_ms.has_value())
        pending_value_ = PendingValue{std::clamp(level, 0.0F, 1.0F), plan.send == Send::OPEN};
      send_oneway_(plan.send == Send::OPEN ? IOHC::RemoteButton::Open : IOHC::RemoteButton::Close);
      break;
    case Send::STOP:
      send_oneway_(IOHC::RemoteButton::Stop);
      break;
    case Send::POSITION:
      // The 1W position is open percent (100 on): the plan's percent is
      // closure (0 on).
      send_oneway_(IOHC::RemoteButton::Position, 100 - plan.position_percent);
      break;
    case Send::NOTHING:
    default:
      break;
  }
}

void IOHCLight::send_oneway_(IOHC::RemoteButton button, int open_percent) {
  remote_.cmd(button, open_percent);
  // The command has gone out to the radio; what it asked for is shown on the
  // next loop, the way laberning's light handles the report of its command.
  this->defer([this, button, open_percent]() { this->sent_(button, open_percent); });
}

void IOHCLight::sent_(IOHC::RemoteButton button, int open_percent) {
  if (two_way_)
    return;
  // The pending timed value belongs to this command if the command runs its way.
  std::optional<PendingValue> pending;
  if (pending_value_.has_value() &&
      ((button == IOHC::RemoteButton::Open && pending_value_->rising) ||
       (button == IOHC::RemoteButton::Close && !pending_value_->rising)))
    pending = std::exchange(pending_value_, std::nullopt);
  // Any command of the light supersedes a stop already armed.
  cancel_stop_();

  if (!has_fade_) {
    // No fade times: on or off by the end it ran to. A stop leaves a level
    // the bridge cannot know, so it shows none.
    if (button == IOHC::RemoteButton::Open)
      show_(1.0F);
    else if (button == IOHC::RemoteButton::Close)
      show_(0.0F);
    else if (button == IOHC::RemoteButton::Position)
      show_(open_percent >= 50 ? 1.0F : 0.0F);
    return;
  }

  oneway::TravelIntent intent;
  switch (button) {
    case IOHC::RemoteButton::Open:
      intent = oneway::TravelIntent::go_to(1.0F);
      break;
    case IOHC::RemoteButton::Close:
      intent = oneway::TravelIntent::go_to(0.0F);
      break;
    case IOHC::RemoteButton::Stop:
      intent = oneway::TravelIntent::stop();
      break;
    case IOHC::RemoteButton::Position:
      intent = oneway::light_intent_for_position(static_cast<float>(open_percent));
      break;
    default:
      return;
  }
  const uint32_t now = millis();
  estimate_ = oneway::travel_after(estimate_, rates_, intent, now);
  publish_estimate_(now);

  if (!pending.has_value() || intent.kind != oneway::TravelIntent::Kind::GO_TO)
    return;
  const bool rising = intent.level >= 1.0F;
  if (rising != pending->rising)
    return;
  // Timed from the estimate as the fade begins, by the same rule that chose
  // the command.
  const auto plan = oneway::plan_slider(estimate_, rates_, now, pending->target, oneway::SliderWay::TIMED);
  const auto sent = rising ? oneway::SliderPlan::Send::OPEN : oneway::SliderPlan::Send::CLOSE;
  if (plan.send == sent && plan.stop_after_ms.has_value()) {
    ESP_LOGD(TAG, "%s: stop in %" PRIu32 " ms at %.0f%%", endpoint_name(), *plan.stop_after_ms,
             pending->target * 100.0F);
    this->set_timeout(STOP_TIMEOUT, *plan.stop_after_ms, [this]() { this->send_oneway_(IOHC::RemoteButton::Stop); });
    return;
  }
  // A fade already going passed the value before the command went out: send
  // what the rule asks for from here.
  send_plan_(plan, pending->target);
}

void IOHCLight::cancel_stop_() { this->cancel_timeout(STOP_TIMEOUT); }

void IOHCLight::apply_fade_() {
  const uint32_t now = millis();
  // Keep the level the estimate has reached; only the rates change.
  if (has_fade_)
    estimate_ = oneway::travel_settled(estimate_, rates_, now);
  has_fade_ = on_ms_ > 0 && off_ms_ > 0;
  rates_ = {on_ms_, off_ms_};
  slider_way_ = slider_frame_ ? oneway::SliderWay::FRAME : oneway::SliderWay::TIMED;
}

void IOHCLight::set_on_duration_live(uint32_t ms) {
  on_ms_ = ms;
  prefs_.putUInt("on_ms", ms);
  cancel_stop_();
  pending_value_.reset();
  apply_fade_();
}

void IOHCLight::set_off_duration_live(uint32_t ms) {
  off_ms_ = ms;
  prefs_.putUInt("off_ms", ms);
  cancel_stop_();
  pending_value_.reset();
  apply_fade_();
}

void IOHCLight::set_slider_frame_live(bool frame) {
  slider_frame_ = frame;
  prefs_.putBool("frame", frame);
  apply_fade_();
}

void IOHCLight::set_status_refresh_interval_live(uint32_t ms) {
  status_refresh_interval_ms_ = ms;
  prefs_.putUInt("refresh_ms", ms);
  if (has_motor_address_)
    parent_->controller2w().set_refresh_interval(motor_address_, ms);
}

void IOHCLight::show_(float level) {
  if (state_ == nullptr)
    return;
  gate_.publish(state_, level > 0.0F, dimmable_ ? std::optional<float>(level) : std::nullopt);
}

void IOHCLight::publish_estimate_(uint32_t now) {
  show_(oneway::travel_level_at(estimate_, rates_, now));
  published_direction_ = oneway::travel_direction_at(estimate_, rates_, now);
  last_publish_ms_ = now;
}

void IOHCLight::loop() {
  if (two_way_ || !has_fade_)
    return;
  const uint32_t now = millis();
  // Publish the moving level about once a second and once more at the end,
  // and settle an arrived fade so its end stays put.
  const auto direction = oneway::travel_direction_at(estimate_, rates_, now);
  if (direction == oneway::TravelDirection::IDLE)
    estimate_ = oneway::travel_settled(estimate_, rates_, now);
  if (oneway::travel_publish_due(direction, published_direction_, last_publish_ms_, now,
                                 oneway::TRAVEL_PUBLISH_INTERVAL_MS))
    publish_estimate_(now);
}

// --- Mode and buttons ---

void IOHCLight::set_two_way(bool two_way) {
  cancel_stop_();
  pending_value_.reset();
  two_way_ = two_way;
  prefs_.putUChar("mode", two_way ? MODE_TWO_WAY : MODE_ONE_WAY);
}

void IOHCLight::press_button(IOHC::RemoteButton button) {
  if (button != IOHC::RemoteButton::Prog2W) {
    remote_.cmd(button);
    return;
  }
  // laberning's two pairing routes, as on the cover: by address when the
  // light declares one, else Discover & Pair.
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

void IOHCLight::dump_config() {
  ESP_LOGCONFIG(TAG, "Somfy IOHC %s Light '%s'", dimmable_ ? "Dimmable" : "On/Off", endpoint_name());
  ESP_LOGCONFIG(TAG, "  Paired (1W): %s", remote_.is_paired() ? "yes" : "no");
  ESP_LOGCONFIG(TAG, "  Mode: %s", two_way_ ? "Two-Way" : "One-Way");
  if (has_fade_) {
    ESP_LOGCONFIG(TAG, "  On/off duration (1W): %" PRIu32 " ms / %" PRIu32 " ms", rates_.rise_ms, rates_.fall_ms);
    ESP_LOGCONFIG(TAG, "  Set position (1W): %s", slider_way_ == oneway::SliderWay::FRAME ? "frame" : "timed");
  }
}

}  // namespace iohc
}  // namespace esphome
