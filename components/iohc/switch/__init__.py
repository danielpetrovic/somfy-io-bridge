"""Somfy IO (io-homecontrol) per-cover config switches.

Two boolean switches sharing one generic class (same one-class-many-types
pattern as button/'s RemoteButton dispatch, rather than a separate C++ class
per switch):

- my_pattern: toggles one cover between the simple (off - single 0xd8
  recall frame, what plain shutters and shades need) and extended (on -
  16-byte main=0xD200 sequence, needed to recall tilt on a blind, GitHub
  issue #1) My/Set My patterns - see IOHC::RemoteButton::Vent/SetMy in
  iohc_remote1w.h for the full picture.
- invert: swaps which RemoteButton actually gets sent for Open/Close at
  the component boundary, for an installation where HA's own open/close
  convention comes out backwards (GitHub issue #3) - see
  IOHCCover::control()'s own comments for the full picture.

Both are seeded on first-ever boot from their own cover/__init__.py YAML
option (my_pattern / invert); once toggled from Home Assistant, the
persisted NVS value wins over the YAML default on every subsequent boot.

A third type is a device of its own, not a cover setting:

- on_off: an io on/off receiver (IOHCOnOffSwitch, iohc_onoff_switch.h), with
  its own 1W identity, motor_address and Mode, like a cover or a light. In
  Two-Way it is laberning/home_io_control's IOHomeSwitch (0 on, 100 off, the
  state the device reports); in One-Way on is open and off is close.
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import switch
from esphome.const import CONF_TYPE

from .. import IOHCComponent, IOHCCoverSettings, IOHCDevice, iohc_ns
from ..cover import _validate_refresh_interval, validate_hex_string

CODEOWNERS = ["@danielpetrovic"]
DEPENDENCIES = ["iohc"]

CONF_COVER_ID = "cover_id"

IOHCConfigSwitch = iohc_ns.class_("IOHCConfigSwitch", switch.Switch, cg.Component)
ConfigSwitchType = iohc_ns.enum("ConfigSwitchType", is_class=True)

TYPES = {
    "my_pattern": ConfigSwitchType.MY_PATTERN,
    "invert": ConfigSwitchType.INVERT,
}

CONF_IOHC_ID = "iohc_id"
CONF_BROADCAST_TYPE = "broadcast_type"
CONF_MANUFACTURER = "manufacturer"
CONF_NODE = "node"
CONF_KEY = "key"
CONF_MOTOR_ADDRESS = "motor_address"
CONF_LOW_POWER = "low_power"
CONF_STATUS_REFRESH_INTERVAL = "status_refresh_interval"
TYPE_ON_OFF = "on_off"

IOHCOnOffSwitch = iohc_ns.class_("IOHCOnOffSwitch", switch.Switch, cg.Component, IOHCDevice)

CONFIG_SWITCH_SCHEMA = switch.switch_schema(IOHCConfigSwitch).extend(
    {
        cv.Required(CONF_COVER_ID): cv.use_id(IOHCCoverSettings),
    }
).extend(cv.COMPONENT_SCHEMA)

ON_OFF_SCHEMA = switch.switch_schema(IOHCOnOffSwitch).extend(
    {
        cv.GenerateID(CONF_IOHC_ID): cv.use_id(IOHCComponent),
        # Broadcast group (see sDevicesType in iohc_utils.h): 15 is "On / Off Switch".
        cv.Optional(CONF_BROADCAST_TYPE, default=15): cv.int_range(min=0, max=15),
        cv.Optional(CONF_MANUFACTURER, default=2): cv.int_range(min=0, max=255),
        # Fixed 1W remote identity (One-Way), as on a cover.
        cv.Optional(CONF_NODE, default=""): validate_hex_string(6),
        cv.Optional(CONF_KEY, default=""): cv.sensitive(validate_hex_string(32)),
        # The receiver's own io address (Two-Way: pairing by address,
        # commands and status reads; the RSSI sensor).
        cv.Optional(CONF_MOTOR_ADDRESS, default=""): validate_hex_string(6),
        cv.Optional(CONF_LOW_POWER, default=False): cv.boolean,
        cv.Optional(CONF_STATUS_REFRESH_INTERVAL, default="0s"): cv.All(
            cv.positive_time_period_milliseconds, _validate_refresh_interval
        ),
    }
).extend(cv.COMPONENT_SCHEMA)

CONFIG_SCHEMA = cv.typed_schema(
    {
        "my_pattern": CONFIG_SWITCH_SCHEMA,
        "invert": CONFIG_SWITCH_SCHEMA,
        TYPE_ON_OFF: ON_OFF_SCHEMA,
    },
    lower=True,
)


async def to_code(config):
    var = await switch.new_switch(config)
    await cg.register_component(var, config)

    if config[CONF_TYPE] == TYPE_ON_OFF:
        # The switch's own id: a stable NVS namespace for its 1W identity and
        # saved Mode, independent of its Home Assistant name.
        cg.add(var.set_nvs_key(str(config["id"])))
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
        return

    cover_var = await cg.get_variable(config[CONF_COVER_ID])
    cg.add(var.set_cover(cover_var))
    cg.add(var.set_switch_type(TYPES[config[CONF_TYPE]]))
