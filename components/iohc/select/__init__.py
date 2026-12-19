"""Somfy IO (io-homecontrol) per-device mode select.

Switches one cover or light between "One-Way" (default: 1W commands as this bridge's
own 1W remote, the position estimated from the travel time) and "Two-Way"
(2W commands to a motor paired to this bridge, confirmed by the motor, with
its real position). The other entities' (1W)/(2W) suffixes name the mode
they belong to. The mode is stored as a number, so renaming these labels
keeps every cover's saved mode. See IOHCCover::Mode in cover/iohc_cover.h.

IOHCCover::Mode keeps the numeric value (1) of a retired third mode,
"Open / My / Close", only so a cover whose saved mode is still that byte is
migrated to One-Way at boot (see IOHCCover::setup()).

The select works for any device (cover_id, light_id or switch_id): index 1 is
Two-Way, and the device maps it to its own saved mode (IOHCDevice::set_two_way()),
so the options never have to index-align with IOHCCover::Mode's values.
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import select

from esphome.const import CONF_TYPE

from .. import IOHCFadeSettings, device_id_schema, get_device, iohc_ns, validate_one_device

CODEOWNERS = ["@danielpetrovic"]
DEPENDENCIES = ["iohc"]

IOHCModeSelect = iohc_ns.class_("IOHCModeSelect", select.Select, cg.Component)

MODE_OPTIONS = ["One-Way", "Two-Way"]

IOHCSetPositionSelect = iohc_ns.class_("IOHCSetPositionSelect", select.Select, cg.Component)
SET_POSITION_OPTIONS = ["Timed", "Frame"]
CONF_LIGHT_ID = "light_id"

MODE_SCHEMA = cv.All(
    select.select_schema(IOHCModeSelect).extend(device_id_schema()).extend(cv.COMPONENT_SCHEMA),
    validate_one_device,
)

# A light's Set Position (1W): how a One-Way brightness reaches the light.
SET_POSITION_SCHEMA = select.select_schema(IOHCSetPositionSelect).extend(
    {cv.Required(CONF_LIGHT_ID): cv.use_id(IOHCFadeSettings)}
).extend(cv.COMPONENT_SCHEMA)

# "mode" is the default type, so a Mode select needs no type: key.
CONFIG_SCHEMA = cv.typed_schema(
    {"mode": MODE_SCHEMA, "set_position": SET_POSITION_SCHEMA},
    lower=True,
    default_type="mode",
)


async def to_code(config):
    if config[CONF_TYPE] == "set_position":
        var = await select.new_select(config, options=SET_POSITION_OPTIONS)
        await cg.register_component(var, config)
        light_var = await cg.get_variable(config[CONF_LIGHT_ID])
        cg.add(var.set_light(light_var))
        return
    var = await select.new_select(config, options=MODE_OPTIONS)
    await cg.register_component(var, config)
    device = await get_device(config)
    cg.add(var.set_device(device))
