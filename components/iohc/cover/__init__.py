"""Somfy IO (io-homecontrol) cover platform.

One IOHCCover = one physical motor. In One-Way mode it is a paired virtual
1W remote (IOHC::IOHCRemote1W, iohc_remote1w.h/.cpp) and the position is a
local travel-time estimate (BlindPosition). In Two-Way mode the bridge
commands the motor over 2W under its own system key (IOHC::IOHCController2W)
and shows the position the motor reports; that needs motor_address (the
motor's own address, not the node/key identity below) and a pairing with
Program (2W). See iohc.h for why the component uses a flat layout.
"""

import re

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor, cover, text_sensor
from esphome.const import (
    CONF_DEVICE_CLASS,
    CONF_DEVICE_ID,
    CONF_DISABLED_BY_DEFAULT,
    CONF_ID,
    CONF_NAME,
    DEVICE_CLASS_BATTERY,
    ENTITY_CATEGORY_DIAGNOSTIC,
)

from .. import IOHCComponent, IOHCCoverSettings, IOHCDevice, iohc_ns

CODEOWNERS = ["@danielpetrovic"]
DEPENDENCIES = ["iohc"]
AUTO_LOAD = ["binary_sensor", "text_sensor"]

CONF_IOHC_ID = "iohc_id"
CONF_BROADCAST_TYPE = "broadcast_type"
CONF_MANUFACTURER = "manufacturer"
CONF_NODE = "node"
CONF_KEY = "key"
CONF_MOTOR_ADDRESS = "motor_address"
CONF_LOW_POWER = "low_power"
CONF_STATUS_REFRESH_INTERVAL = "status_refresh_interval"
CONF_BATTERY = "battery"
CONF_BATTERY_LOW = "battery_low"
CONF_BATTERY_STATE = "battery_state"
CONF_MY_PATTERN = "my_pattern"
CONF_INVERT = "invert"
CONF_TRAVEL_TIME_OPEN = "travel_time_open"
CONF_TRAVEL_TIME_CLOSE = "travel_time_close"

IOHCCover = iohc_ns.class_("IOHCCover", cover.Cover, cg.Component, IOHCDevice, IOHCCoverSettings)


def validate_hex_string(length):
    pattern = re.compile(rf"^[0-9a-fA-F]{{{length}}}$")

    def validator(value):
        value = cv.string_strict(value)
        if value == "":
            return value  # not set - auto-generate and persist on-device instead
        if not pattern.match(value):
            raise cv.Invalid(f"must be exactly {length} hex characters (or empty to auto-generate)")
        return value.lower()

    return validator


def _validate_refresh_interval(value):
    # The Status Refresh Interval (2W) number's range: 0 (off) or 1 to 240 min.
    if 0 < value.total_milliseconds < 60000:
        raise cv.Invalid("status_refresh_interval must be 0s (off) or at least 1min")
    if value.total_milliseconds > 240 * 60000:
        raise cv.Invalid("status_refresh_interval must be at most 240min (4h); use 0s to turn it off")
    return value


def _battery_entities(config):
    """battery: true creates laberning/home_io_control's two battery entities
    (Battery Low, Battery) under the cover's own device, unless given
    explicitly. Both are enabled by default here (Battery is disabled by
    default in that component)."""
    if not cv.boolean(config.get(CONF_BATTERY, False)):
        return config
    config = dict(config)
    low = {CONF_NAME: "Battery Low"}
    state = {CONF_NAME: "Battery"}
    if CONF_DEVICE_ID in config:
        low[CONF_DEVICE_ID] = config[CONF_DEVICE_ID]
        state[CONF_DEVICE_ID] = config[CONF_DEVICE_ID]
    config.setdefault(CONF_BATTERY_LOW, low)
    config.setdefault(CONF_BATTERY_STATE, state)
    return config


CONFIG_SCHEMA = cv.All(_battery_entities, cover.cover_schema(IOHCCover, device_class="shutter").extend(
    {
        # Two-Way mode: publish the coarse battery level a battery or solar
        # motor includes in every status reply (byte 1, bits 5-6: 3, 2 or
        # 1), as laberning/home_io_control's `battery: true`: a Battery Low
        # binary sensor and a Battery text sensor (High / Medium / Low, the
        # names the TaHoma app shows). Nothing extra goes over the radio. A
        # mains motor reports no level and both stay without a state.
        cv.Optional(CONF_BATTERY, default=False): cv.boolean,
        cv.Optional(CONF_BATTERY_LOW): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_BATTERY, entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
        cv.Optional(CONF_BATTERY_STATE): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC, icon="mdi:battery"
        ),
        cv.GenerateID(CONF_IOHC_ID): cv.use_id(IOHCComponent),
        # Broadcast group the motor listens on (see sDevicesType in
        # iohc_utils.h). The default 0 ("All") is upstream's default and
        # works with Somfy io roller shutter motors.
        cv.Optional(CONF_BROADCAST_TYPE, default=0): cv.int_range(min=0, max=15),
        cv.Optional(CONF_MANUFACTURER, default=2): cv.int_range(min=0, max=255),
        # Optional: bonded identity from YAML/secrets.yaml instead of a
        # randomly generated one that only lives in this board's own flash.
        # If a board ever dies, a replacement flashed with the same node/key
        # reproduces the exact same identity - no re-pairing needed. Leave
        # unset to keep the original random-generate-and-persist-on-device
        # behavior. node = 6 hex chars (3 bytes), key = 32 hex chars (16
        # bytes, AES-128).
        cv.Optional(CONF_NODE, default=""): validate_hex_string(6),
        cv.Optional(CONF_KEY, default=""): cv.sensitive(validate_hex_string(32)),
        # The motor's own io address (6 hex chars), not the node/key above
        # (this bridge's 1W virtual remote identity). Two-Way needs it:
        # Program (2W) pairs the motor by it, and 2W commands and status
        # reads go to it. A hub that controls the motor shows it (TaHoma: the
        # Overkiz unique_id, see README); Discover & Pair (Program (2W)
        # without it) logs it when the motor answers. Optional: leave unset
        # for One-Way only.
        cv.Optional(CONF_MOTOR_ADDRESS, default=""): validate_hex_string(6),
        # The motor is a low-power (battery) receiver: its 2W frames need the
        # wake-up preamble. Same meaning as laberning/home_io_control's
        # per-device `low_power:`; read by 2W commands and pair_device.
        cv.Optional(CONF_LOW_POWER, default=False): cv.boolean,
        # Two-Way mode: read the motor's status whenever it has reported none
        # for this long, so a change the bridge did not hear (a Situo, another
        # controller) shows up within the interval. laberning/home_io_control's
        # status_refresh_interval: 1 to 240 min, 0s (the default) = off. A
        # low_power motor is woken on every read, so refresh it every hour or
        # more, or not at all.
        cv.Optional(CONF_STATUS_REFRESH_INTERVAL, default="0s"): cv.All(
            cv.positive_time_period_milliseconds, _validate_refresh_interval
        ),
        # Which My/Set My pattern this motor starts on - see
        # IOHC::RemoteButton::Vent/SetMy in iohc_remote1w.h; each works for
        # its own device type. "auto" (the default) resolves from
        # device_class: "blind" (tilt-capable) gets "extended" (the only
        # pattern that recalls tilt, GitHub issue #1); anything else gets
        # "simple" (what plain shutters and shades need; "extended" did not
        # work on plain shutters). Override explicitly if a specific motor
        # needs the other pattern despite its device_class. This is only a
        # first-boot seed, not a hard lock - the per-cover My Pattern
        # switch (config entity, components/iohc/switch/) can flip it live
        # from Home Assistant afterward without reflashing; once toggled, the
        # persisted NVS value wins over this YAML default from then on.
        cv.Optional(CONF_MY_PATTERN, default="auto"): cv.one_of("auto", "simple", "extended", lower=True),
        # Some installations have both motor axes wired/configured so HA's
        # own open=extended, close=retracted convention comes out backwards
        # (reported: GitHub issue #3 - an awning where Open retracted it and
        # Close extended it). Swaps which RemoteButton actually gets sent
        # for Open/Close at the component boundary, and mirrors the
        # position estimate and 2W feedback back to HA-space, so the entity
        # reports the same orientation it accepts - see iohc_cover.cpp's
        # control()/loop()/on_2w_report() for the
        # full picture of what that touches. This is only a first-boot
        # seed, not a hard lock - the per-cover Invert Direction switch
        # (config entity, components/iohc/switch/) can flip it live from
        # Home Assistant afterward without reflashing, same as my_pattern
        # above.
        cv.Optional(CONF_INVERT, default=False): cv.boolean,
        # Travel time per direction, per cover: covers differ, and so do
        # the two directions of one cover (GitHub issue #4). One-Way only:
        # it drives the displayed position while a cover moves (the command
        # itself carries the exact percentage); Two-Way shows the motor's
        # reported position instead. Always HA-space (matches
        # what the "Travel Time Open"/"Travel Time Close" number entities
        # display), independent of Invert Direction - see
        # apply_travel_times_() in iohc_cover.cpp for the raw-space
        # mapping. First-boot seed only, same as my_pattern/invert above -
        # the per-cover number entities (components/iohc/number/) can
        # change it live from Home Assistant afterward without reflashing.
        cv.Optional(CONF_TRAVEL_TIME_OPEN, default=25): cv.int_range(min=1, max=120),
        cv.Optional(CONF_TRAVEL_TIME_CLOSE, default=25): cv.int_range(min=1, max=120),
    }
).extend(cv.COMPONENT_SCHEMA))


async def to_code(config):
    var = await cover.new_cover(config)
    await cg.register_component(var, config)

    # Deliberately the cover's own YAML component id (e.g. "garden_shutter_io"),
    # not get_object_id() - see the comment on set_nvs_key() in iohc_cover.h for
    # why: this must stay stable across HA-side entity/device naming changes
    # (like adding a device_id for a per-cover sub-device) so it never silently
    # orphans an already-bonded motor's persisted identity/sequence.
    cg.add(var.set_nvs_key(str(config[CONF_ID])))

    parent = await cg.get_variable(config[CONF_IOHC_ID])
    cg.add(var.set_parent(parent))
    cg.add(var.set_type(config[CONF_BROADCAST_TYPE]))
    cg.add(var.set_manufacturer(config[CONF_MANUFACTURER]))
    if config[CONF_NODE]:
        cg.add(var.set_fixed_node(config[CONF_NODE]))
    if config[CONF_KEY]:
        cg.add(var.set_fixed_key(config[CONF_KEY]))
    if config[CONF_MOTOR_ADDRESS]:
        cg.add(var.set_motor_address(config[CONF_MOTOR_ADDRESS]))
    cg.add(var.set_low_power_2w(config[CONF_LOW_POWER]))
    cg.add(var.set_status_refresh_interval_ms(config[CONF_STATUS_REFRESH_INTERVAL].total_milliseconds))
    if CONF_BATTERY_LOW in config:
        low = await binary_sensor.new_binary_sensor(config[CONF_BATTERY_LOW])
        cg.add(var.set_battery_low_sensor(low))
    if CONF_BATTERY_STATE in config:
        state = await text_sensor.new_text_sensor(config[CONF_BATTERY_STATE])
        cg.add(var.set_battery_state_sensor(state))

    my_pattern = config[CONF_MY_PATTERN]
    if my_pattern == "auto":
        my_pattern_extended = config[CONF_DEVICE_CLASS] == "blind"
    else:
        my_pattern_extended = my_pattern == "extended"
    # Seeds the NVS-persisted live value on first-ever boot only - once the
    # My Pattern switch (components/iohc/switch/) is toggled from HA, that
    # persisted value wins over this YAML default from then on.
    cg.add(var.set_my_pattern_default_extended(my_pattern_extended))

    # Same first-boot-seed-only pattern as my_pattern above.
    cg.add(var.set_invert_default(config[CONF_INVERT]))

    cg.add(var.set_travel_time_open_default(config[CONF_TRAVEL_TIME_OPEN]))
    cg.add(var.set_travel_time_close_default(config[CONF_TRAVEL_TIME_CLOSE]))
