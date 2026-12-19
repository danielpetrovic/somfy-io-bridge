#pragma once

#include <optional>

#include "esphome/core/component.h"
#include "esphome/components/cover/cover.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "../iohc.h"
#include "../iohc_remote1w.h"
#include "../iohc_device.h"
#include <Preferences.h>

namespace esphome {
namespace iohc {

class IOHCCover : public cover::Cover, public Component, public IOHCDevice, public IOHCCoverSettings {
 public:
  // POSITION ("One-Way", the default): sends percentage targets to the
  //   motor over 1W, which lands where commanded. The displayed position
  //   between send and arrival is a local BlindPosition travel-time
  //   estimate (animates "still moving" in HA), clamped to land on the
  //   commanded target.
  // TWO_WAY ("Two-Way"): commands over 2W under this bridge's system key,
  //   confirmed by the motor, with the motor's real reported position. Needs
  //   the motor paired with Program (2W).
  //
  // MY: a retired mode (3 discrete states: closed / My-or-stopped / open, no
  // time tracking). Its numeric value is kept only so a cover whose
  // persisted "mode" byte is still 1 is migrated to POSITION instead of
  // being read as something else (see setup()). Never construct this value
  // outside that migration check.
  enum class Mode : uint8_t { POSITION = 0, MY = 1, TWO_WAY = 2 };

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  cover::CoverTraits get_traits() override;

  void set_parent(IOHCComponent *parent) { parent_ = parent; }
  void set_type(uint8_t type) { type_ = type; }
  void set_manufacturer(uint8_t manufacturer) { manufacturer_ = manufacturer; }
  // Compile-time seed only - resolved (auto/simple/extended -> plain bool)
  // by cover/__init__.py's my_pattern option, called by codegen before
  // setup()/cover_prefs_ exist. Only used as the NVS fallback on
  // first-ever boot - see setup() and set_my_pattern_extended() below for
  // the actual live value the remote uses.
  void set_my_pattern_default_extended(bool extended) { my_pattern_default_extended_ = extended; }

  bool get_my_pattern_extended() const override { return my_pattern_extended_; }
  // My Pattern switch's write_state() entry point - persists to NVS and
  // immediately forwards the new value to remote_, mirrors set_mode()'s
  // own pattern exactly. See IOHC::RemoteButton::Vent/SetMy in
  // iohc_remote1w.h for what this actually controls.
  void set_my_pattern_extended(bool extended) override;

  // Compile-time seed only - resolved from cover/__init__.py's invert
  // option, called by codegen before setup()/cover_prefs_ exist. Only
  // used as the NVS fallback on first-ever boot - see setup() and
  // set_invert() below for the actual live value control()/loop() use.
  void set_invert_default(bool invert) { invert_default_ = invert; }

  bool get_invert() const override { return invert_; }
  // Invert Direction switch's write_state() entry point - persists to NVS
  // and updates the live value, mirrors set_my_pattern_extended()'s own
  // pattern exactly. See control()'s own comments for what this actually
  // flips (which RemoteButton gets sent, and the HA-space/motor-space
  // conversion on both the command and position-readback sides).
  void set_invert(bool invert) override;

  // Compile-time seeds only - resolved from cover/__init__.py's
  // travel_time_open/travel_time_close options, called by codegen before
  // setup()/cover_prefs_ exist. Only used as the NVS fallback on
  // first-ever boot - see setup() and set_travel_time_open()/
  // set_travel_time_close() below for the actual live values.
  void set_travel_time_open_default(uint32_t seconds) { travel_time_open_default_ = seconds; }
  void set_travel_time_close_default(uint32_t seconds) { travel_time_close_default_ = seconds; }

  // These are always in HA space (matches what the "Travel Time Open"/
  // "Travel Time Close" number entities display) - GitHub issue #4's own
  // ask, so a user's "open" here always means what HA calls open,
  // regardless of Invert Direction. apply_travel_times_() is what
  // translates that into the raw/motor-space assignment BlindPosition
  // actually needs (see its own comment for why that mapping has to
  // flip when invert_ is on).
  uint32_t get_travel_time_open() const override { return travel_time_open_; }
  void set_travel_time_open(uint32_t seconds) override;
  uint32_t get_travel_time_close() const override { return travel_time_close_; }
  void set_travel_time_close(uint32_t seconds) override;

  // Optional (6/32 hex chars). If both set, the bonded identity comes from
  // YAML/secrets.yaml instead of being randomly generated into this board's
  // own flash - see IOHC::IOHCRemote1W::begin() for why.
  void set_fixed_node(const std::string &node_hex) { fixed_node_hex_ = node_hex; }
  void set_fixed_key(const std::string &key_hex) { fixed_key_hex_ = key_hex; }
  // The cover's own YAML component id (e.g. "garden_shutter_io"), NOT
  // get_object_id() - deliberately decoupled from HA's entity/device naming.
  // Used only to derive a stable NVS namespace for bonded identity + persisted
  // cover state (position/mode). get_object_id() depends on the entity's
  // name/device_id assignment, which is a presentation choice that can change
  // (e.g. switching a cover to its own HA sub-device) without us intending to
  // orphan already-bonded motors or reset their sequence counters.
  void set_nvs_key(const std::string &key) { nvs_key_ = key; }

  IOHC::IOHCRemote1W &remote() { return remote_; }

  Mode get_mode() const { return mode_; }
  void set_mode(Mode mode);
  // IOHCDevice: the Mode select and the helper buttons.
  void set_two_way(bool two_way) override { set_mode(two_way ? Mode::TWO_WAY : Mode::POSITION); }
  void press_button(IOHC::RemoteButton button) override;

  // Dedicated My button entry point (as opposed to Prog/Identify, which only
  // need to fire the radio command). My also has to update the cover's own
  // displayed position/state, same as the position-slider path in control()
  // does - otherwise the motor moves but Home Assistant keeps showing the
  // stale position. Mirrors the get_stop() branch in control() exactly,
  // just sending Vent instead of Stop.
  void press_my();

  // "Program (2W)" button: laberning's Discover & Pair
  // (IOHC::IOHCController2W::discover_and_pair()). Whichever device answers
  // the discovery is paired; the log names it and the cover that declares it.
  void press_prog2w();

  // The motor is a low-power (battery) receiver: its 2W frames need the
  // wake-up preamble (laberning's per-device `low_power:`).
  void set_low_power_2w(bool low_power) { low_power_2w_ = low_power; }
  bool low_power_2w() const override { return low_power_2w_; }
  // IOHCEndpoint: the 2W engine controls this cover while its Mode is Two-Way.
  bool is_two_way() const override { return mode_ == Mode::TWO_WAY; }
  const char *endpoint_name() const override { return LOG_STR_ARG(this->get_log_name()); }
  // Compile-time value (YAML status_refresh_interval), used until the
  // Status Refresh Interval (2W) number is changed; that value is kept in
  // NVS and wins from then on (see setup()).
  void set_status_refresh_interval_ms(uint32_t ms) { status_refresh_interval_ms_ = ms; }
  uint32_t get_status_refresh_interval_ms() const override { return status_refresh_interval_ms_; }
  void set_status_refresh_interval_live(uint32_t ms) override;

  // The motor's own io address (6 hex chars), NOT this bridge's 1W virtual
  // remote identity (node/key above, a separate, locally-generated
  // address). Required for pairing by address with Program (2W) and for
  // Two-Way mode - see README for how to find it.
  void set_motor_address(const std::string &motor_address_hex);
  // A Two-Way report from IOHCController2W: a status poll reply or a
  // status update, authenticated under this bridge's key (never a passively
  // overheard frame). Closures are motor space (0 open, 100 closed);
  // nullopt when the report holds none. `moving` is the controller's verdict
  // (classify_stopped_report()). Sets the position and the direction the way
  // laberning/home_io_control's on_device_update_() does.
  void on_2w_report(std::optional<float> current_closure, std::optional<float> target_closure, bool moving) override;
  // A Two-Way command did not get through: its predicted movement is withdrawn
  // (rollback_optimistic()); a failed stop gives back the movement it replaced.
  // `resendable`: the motor answered none of the tries, or answered "session
  // interrupted" (as opposed to really refusing the command); with Confirm
  // And Resend on, such a command is sent again (see check_2w_resend_()).
  void on_2w_command_failed(bool was_stop, bool resendable) override;

  // Passive 2W status (cmd 0x04 answer of a motor, overheard while another
  // controller polls it; see IOHCComponent::on_receive()). Nothing here can
  // reach this cover's own position/state: a passively decoded frame has no
  // integrity check, so it only feeds the log and One-Way Confirm And
  // Resend's checks, never the entity used for control.
  //
  // commander_matches(): the frame's "Commander" field is this cover's own
  // virtual remote address, i.e. our bridge sent the last command the motor
  // obeyed. motor_matches(): the frame was sent by this cover's configured
  // motor_address (needs motor_address, optional).
  bool commander_matches(const uint8_t *commander) const override;
  bool motor_matches(const uint8_t *source) const override;
  // Closures are 0 = open, 100 = closed. target_valid is false when the
  // target echoes a non-position command (stop, vent, ...); stopped is the
  // motor's own execution state.
  void on_status_heard(float target_closure, bool target_valid, float current_closure, bool current_valid,
                       bool stopped, uint8_t status, bool commander_is_ours, float rssi_dbm, float afc_hz) override;
  // Any frame sent by this cover's motor_address, decoded or not. RSSI is a
  // property of the reception, so a misdecoded payload cannot corrupt it.
  void update_last_rssi(float rssi_dbm) override;
  void set_last_rssi_sensor(sensor::Sensor *s) override { last_rssi_sensor_ = s; }
  // battery: true (laberning/home_io_control's Battery Low and Battery).
  void set_battery_low_sensor(binary_sensor::BinarySensor *s) { battery_low_sensor_ = s; }
  void set_battery_state_sensor(text_sensor::TextSensor *s) { battery_state_sensor_ = s; }
  bool has_battery_sensors() const override { return battery_low_sensor_ != nullptr || battery_state_sensor_ != nullptr; }
  // A coarse battery level from a Two-Way status report (BatteryState:
  // 1 low, 2 normal, 3 full; 0 is no level, a mains motor).
  void on_battery_level(uint8_t level) override;

 protected:
  void control(const cover::CoverCall &call) override;

  IOHCComponent *parent_{};
  IOHC::IOHCRemote1W remote_;
  // Real defaults (GitHub issue #4 - one fixed 25s constant couldn't fit
  // two differently-geared covers on the same board, or even both
  // directions of the same cover). Purely cosmetic in Mode::POSITION
  // (real commands carry an exact percentage, the motor lands there
  // regardless of this estimate's accuracy) but genuinely affects how
  // closely the displayed position tracks reality in Mode::MY, where
  // Open/Close never carry a percentage at all and this estimate is the
  // only thing driving the displayed position while moving.
  uint32_t travel_time_open_default_{25};
  uint32_t travel_time_close_default_{25};
  uint32_t travel_time_open_{25};
  uint32_t travel_time_close_{25};
  // Pushes travel_time_open_/travel_time_close_ into remote_, swapping
  // which one lands in BlindPosition's raw-space "open" slot vs "close"
  // slot when invert_ is on - travel_time_open_/close_ themselves always
  // stay in HA space (see their own comment), but BlindPosition's
  // startOpening()/startClosing() operate in raw/motor space, same
  // reasoning as target_raw_opening_ below. Called from setup() and
  // whenever invert_, travel_time_open_, or travel_time_close_ change.
  void apply_travel_times_();
  uint8_t type_{0};
  uint8_t manufacturer_{2};
  bool my_pattern_default_extended_{true};
  bool my_pattern_extended_{true};
  bool invert_default_{false};
  bool invert_{false};
  std::string fixed_node_hex_;
  std::string fixed_key_hex_;
  std::string nvs_key_;
  IOHC::address motor_address_{};
  bool has_motor_address_{false};
  bool low_power_2w_{false};
  uint32_t status_refresh_interval_ms_{0};
  // Two-Way direction (platform_cover.cpp): the last reported closure, the
  // predicted target of our own command until a report supersedes it, and
  // the direction a stop replaced.
  float last_2w_closure_{-1.0f};
  float predicted_2w_target_{-1.0f};
  cover::CoverOperation stop_replaced_operation_{cover::COVER_OPERATION_IDLE};
  bool stop_pending_{false};
  // Direction of travelling from one closure to another (operation_toward()).
  cover::CoverOperation operation_toward_(float from_closure, float to_closure) const;
  sensor::Sensor *last_rssi_sensor_{nullptr};
  binary_sensor::BinarySensor *battery_low_sensor_{nullptr};
  text_sensor::TextSensor *battery_state_sensor_{nullptr};

  // Confirm And Resend, Two-Way: the last 2W command (main bytes and the
  // closure it asks for, -1 for a stop), and a resend scheduled after a
  // command the motor did not answer at all or answered "session interrupted". A newer command, a report that
  // shows the command arrived, One-Way mode or the switch turned off drop it.
  void send_2w_(uint8_t main0, uint8_t main1, float target_closure);
  void check_2w_resend_();
  void cancel_2w_resend_();
  uint8_t last_2w_main0_{0};
  uint8_t last_2w_main1_{0};
  float last_2w_target_{-1.0f};
  uint32_t resend_2w_due_ms_{0};
  bool resend_2w_armed_{false};
  uint8_t resends_2w_{0};

  // Confirm And Resend, One-Way (switch "Confirm And Resend"). A 1W command gets
  // no reply, but the motor's status answer, overheard when a hub polls it
  // (a TaHoma does about 35 s later), carries its position: closure = 100 -
  // the open percent we sent (Open 0, Close 100, Position p -> 100 - p).
  // After an Open, Close
  // or Position in Mode::POSITION the cover waits for an answer that matches;
  // without one it sends the same command again (see check_confirmation_()).
  void arm_confirmation_(IOHC::RemoteButton button, int percent, float expected_closure);
  void check_confirmation_();
  // Takes the motor's real position over as this cover's state (see
  // on_status_heard() for when that is allowed).
  void adopt_real_position_(float closure_percent);
  bool confirm_pending_{false};
  IOHC::RemoteButton pending_button_{IOHC::RemoteButton::Open};
  int pending_percent_{-1};
  float pending_expected_closure_{0.0f};
  uint32_t pending_first_ms_{0};
  uint32_t pending_sent_ms_{0};
  uint8_t pending_resends_{0};

  Mode mode_{Mode::POSITION};
  // Explicitly global-scoped: inside esphome::iohc, unqualified "Preferences"
  // resolves to esphome's OWN esphome::Preferences (aka esp32::ESP32Preferences,
  // pulled in transitively via esphome/core/preferences.h through cover.h) -
  // a completely different class with no begin()/getUChar()/etc. Arduino's
  // global ::Preferences (from <Preferences.h>) is what we actually want,
  // same one iohc_remote1w.h uses without issue since that file lives in the
  // separate global namespace IOHC, not under esphome::, so no collision there.
  ::Preferences cover_prefs_;
  std::string cover_prefs_namespace_;

  // Percent (0-100, ESPHome convention: 100=open) the local BlindPosition
  // estimate should stop at. BlindPosition itself only knows how to run to a
  // full extreme (0 or 100) - upstream's own iohcRemote1W has separate
  // target-tracking logic (remote.targetPosition + updatePositions()) that
  // wasn't ported into IOHCRemote1W, so without this the software estimate
  // would run all the way to 0/100 regardless of what was actually
  // requested, even though the real motor stops correctly on its own.
  // -1 means "no target set" (Stop was called, or nothing requested yet).
  // Only meaningful in Mode::POSITION.
  float target_position_{-1.0f};
  // Which direction the tracker itself is actually moving in raw/motor
  // space - NOT the same as current_operation, which stays in HA space
  // (see control()'s own comments). With Invert Direction on, pressing
  // Open sends Close to the motor, so current_operation correctly says
  // OPENING while the tracker is really counting down - loop()'s
  // reached-target check needs to know the tracker's own real direction,
  // not the HA-facing one, or it picks the wrong comparison and snaps
  // straight to the raw target instead of animating.
  bool target_raw_opening_{true};
};

}  // namespace iohc
}  // namespace esphome
