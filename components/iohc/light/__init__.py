"""Somfy IO (io-homecontrol) light platform.

One IOHCLight = one io light receiver (a dimmer or an on/off light). Ported
from laberning/home_io_control's light platforms: in Two-Way mode it is
IOHomeLight (2W position commands, the level the device reports); in One-Way
mode it is IOHomeOneWayLight (this bridge's own 1W remote identity, on as open
and off as close, an estimated level from the fade times, ADR 0128). The Mode
select switches between them at runtime, as on a cover.

`dimmable:` is an opt-in: a light does not report whether it takes
intermediate levels, so without it the entity is on/off only.
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import light
from esphome.const import CONF_DEFAULT_TRANSITION_LENGTH, CONF_OUTPUT_ID

from .. import IOHCComponent, IOHCDevice, iohc_ns
from ..cover import _validate_refresh_interval, validate_hex_string

CODEOWNERS = ["@danielpetrovic"]
DEPENDENCIES = ["iohc"]

CONF_IOHC_ID = "iohc_id"
CONF_BROADCAST_TYPE = "broadcast_type"
CONF_MANUFACTURER = "manufacturer"
CONF_NODE = "node"
CONF_KEY = "key"
CONF_MOTOR_ADDRESS = "motor_address"
CONF_LOW_POWER = "low_power"
CONF_STATUS_REFRESH_INTERVAL = "status_refresh_interval"
CONF_DIMMABLE = "dimmable"
CONF_ON_DURATION = "on_duration"
CONF_OFF_DURATION = "off_duration"
CONF_SET_POSITION = "set_position"

IOHCLight = iohc_ns.class_("IOHCLight", light.LightOutput, cg.Component, IOHCDevice)

# An ESPHome transition would send a stream of radio commands that replace
# each other; every brightness light applies changes at once unless the YAML
# asks for a fade (laberning's INSTANT_LIGHT_TRANSITION). A transition asked
# for anyway sends only its end value.
INSTANT_LIGHT_TRANSITION = {
    cv.Optional(CONF_DEFAULT_TRANSITION_LENGTH, default="0s"): cv.positive_time_period_milliseconds
}

IOHC_LIGHT_KEYS = {
    cv.GenerateID(CONF_IOHC_ID): cv.use_id(IOHCComponent),
    cv.Optional(CONF_DIMMABLE, default=False): cv.boolean,
    # Broadcast group (see sDevicesType in iohc_utils.h): 6 is "Light".
    cv.Optional(CONF_BROADCAST_TYPE, default=6): cv.int_range(min=0, max=15),
    cv.Optional(CONF_MANUFACTURER, default=2): cv.int_range(min=0, max=255),
    # Fixed 1W remote identity (One-Way), as on a cover; leave empty to
    # generate one and keep it in this board's flash.
    cv.Optional(CONF_NODE, default=""): validate_hex_string(6),
    cv.Optional(CONF_KEY, default=""): cv.sensitive(validate_hex_string(32)),
    # The light receiver's own io address (Two-Way: pairing by address,
    # commands and status reads; the RSSI sensor).
    cv.Optional(CONF_MOTOR_ADDRESS, default=""): validate_hex_string(6),
    cv.Optional(CONF_LOW_POWER, default=False): cv.boolean,
    cv.Optional(CONF_STATUS_REFRESH_INTERVAL, default="0s"): cv.All(
        cv.positive_time_period_milliseconds, _validate_refresh_interval
    ),
    # One-Way: how long the device's own fade takes from off to full and
    # back (laberning's on_duration/off_duration). With both, the light shows
    # an estimated level and a slider value can be sent; without them (0s,
    # the default) it is on/off only and a value goes to its nearer end.
    cv.Optional(CONF_ON_DURATION, default="0s"): cv.positive_time_period_milliseconds,
    cv.Optional(CONF_OFF_DURATION, default="0s"): cv.positive_time_period_milliseconds,
    # One-Way: how a slider value reaches the device. "timed" (default): on
    # or off towards the value and one stop when the estimate reaches it.
    # "frame": one position frame carrying the value, for a device known to
    # obey it. Both need the fade times.
    cv.Optional(CONF_SET_POSITION, default="timed"): cv.one_of("timed", "frame", lower=True),
}


def _light_schema(light_type):
    schema = light.light_schema(IOHCLight, light_type).extend(IOHC_LIGHT_KEYS).extend(cv.COMPONENT_SCHEMA)
    if light_type == light.LightType.BRIGHTNESS_ONLY:
        schema = schema.extend(INSTANT_LIGHT_TRANSITION)
    return schema


def _validate(config):
    # The light type decides which ESPHome keys are accepted, so it is chosen
    # from the raw dimmable: value before the rest of the schema runs.
    light_type = (
        light.LightType.BRIGHTNESS_ONLY
        if cv.boolean(config.get(CONF_DIMMABLE, False))
        else light.LightType.BINARY
    )
    return _light_schema(light_type)(config)


def _has_fade(config):
    return config[CONF_ON_DURATION].total_milliseconds > 0 or config[CONF_OFF_DURATION].total_milliseconds > 0


def _validate_fade(config):
    on_ms = config[CONF_ON_DURATION].total_milliseconds
    off_ms = config[CONF_OFF_DURATION].total_milliseconds
    if (on_ms > 0) != (off_ms > 0):
        raise cv.Invalid("on_duration and off_duration go together: set both or neither")
    if on_ms > 0 and not config[CONF_DIMMABLE]:
        raise cv.Invalid("on_duration and off_duration need dimmable: true")
    if config[CONF_SET_POSITION] == "frame" and on_ms == 0:
        raise cv.Invalid("set_position: frame needs on_duration and off_duration")
    return config


CONFIG_SCHEMA = cv.All(_validate, _validate_fade)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_OUTPUT_ID])
    await cg.register_component(var, config)
    await light.register_light(var, config)

    # The light's own output id: a stable NVS namespace for its 1W identity
    # and saved Mode, independent of its Home Assistant name.
    cg.add(var.set_nvs_key(str(config[CONF_OUTPUT_ID])))
    parent = await cg.get_variable(config[CONF_IOHC_ID])
    cg.add(var.set_parent(parent))
    cg.add(var.set_dimmable(config[CONF_DIMMABLE]))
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
    if _has_fade(config):
        cg.add(
            var.set_fade_durations(
                config[CONF_ON_DURATION].total_milliseconds, config[CONF_OFF_DURATION].total_milliseconds
            )
        )
        cg.add(var.set_slider_frame(config[CONF_SET_POSITION] == "frame"))
