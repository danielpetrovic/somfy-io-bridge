"""Somfy IO (io-homecontrol) per-device setting numbers.

Two seconds-valued numbers sharing one generic class (same one-class-many-
types pattern as switch/'s ConfigSwitchType dispatch, rather than a separate
C++ class per number):

- travel_time_open: how long the local BlindPosition estimate takes to run
  from fully closed to fully open, in HA space.
- travel_time_close: the same for closed, in HA space.

One fixed 25s constant couldn't fit two differently-geared covers on the
same board, or even both directions of the same cover (GitHub issue #4 -
real stopwatch data showed errors running in opposite directions on the
same board). Purely cosmetic in Mode::POSITION (the real command always
carries an exact percentage, the motor lands there regardless), but
genuinely affects how closely the displayed position tracks reality in
Mode::MY, where Open/Close never carry a percentage and this estimate is
the only thing driving what HA shows while moving.

Both are seeded on first-ever boot from their own cover/__init__.py YAML
option (travel_time_open / travel_time_close); once changed from Home
Assistant, the persisted NVS value wins over the YAML default on every
subsequent boot. Always HA-space regardless of Invert Direction - see
IOHCCover::apply_travel_times_() for the raw-space mapping.

More types, same behaviour (the YAML value until changed here, then the saved value):

- status_refresh_interval (any device: cover_id, light_id or switch_id):
  Two-Way reads the device's status whenever it has reported none for this
  many minutes (0 = off), the YAML status_refresh_interval.
- on_duration / off_duration (light_id): a light's One-Way fade times in
  seconds (0 = no level estimate), the YAML on_duration / off_duration.
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import number
from esphome.const import CONF_TYPE, UNIT_MINUTE, UNIT_SECOND

from .. import (
    IOHCCoverSettings,
    IOHCFadeSettings,
    device_id_schema,
    get_device,
    iohc_ns,
    validate_one_device,
)

CODEOWNERS = ["@danielpetrovic"]
DEPENDENCIES = ["iohc"]

CONF_COVER_ID = "cover_id"
CONF_LIGHT_ID = "light_id"

IOHCConfigNumber = iohc_ns.class_("IOHCConfigNumber", number.Number, cg.Component)
ConfigNumberType = iohc_ns.enum("ConfigNumberType", is_class=True)

TYPES = {
    "travel_time_open": ConfigNumberType.TRAVEL_TIME_OPEN,
    "travel_time_close": ConfigNumberType.TRAVEL_TIME_CLOSE,
    "status_refresh_interval": ConfigNumberType.STATUS_REFRESH_INTERVAL,
    "on_duration": ConfigNumberType.ON_DURATION,
    "off_duration": ConfigNumberType.OFF_DURATION,
}

# min, max, step per type. Each range has at most 256 steps, so Home
# Assistant shows every one of them as a slider, like the travel times.
RANGES = {
    "travel_time_open": (1, 120, 1),
    "travel_time_close": (1, 120, 1),
    "status_refresh_interval": (0, 240, 1),
    "on_duration": (0, 25, 0.1),
    "off_duration": (0, 25, 0.1),
}

TRAVEL_SCHEMA = number.number_schema(IOHCConfigNumber, unit_of_measurement=UNIT_SECOND).extend(
    {cv.Required(CONF_COVER_ID): cv.use_id(IOHCCoverSettings)}
).extend(cv.COMPONENT_SCHEMA)

REFRESH_SCHEMA = cv.All(
    number.number_schema(IOHCConfigNumber, unit_of_measurement=UNIT_MINUTE)
    .extend(device_id_schema())
    .extend(cv.COMPONENT_SCHEMA),
    validate_one_device,
)

FADE_SCHEMA = number.number_schema(IOHCConfigNumber, unit_of_measurement=UNIT_SECOND).extend(
    {cv.Required(CONF_LIGHT_ID): cv.use_id(IOHCFadeSettings)}
).extend(cv.COMPONENT_SCHEMA)

CONFIG_SCHEMA = cv.typed_schema(
    {
        "travel_time_open": TRAVEL_SCHEMA,
        "travel_time_close": TRAVEL_SCHEMA,
        "status_refresh_interval": REFRESH_SCHEMA,
        "on_duration": FADE_SCHEMA,
        "off_duration": FADE_SCHEMA,
    },
    lower=True,
)


async def to_code(config):
    number_type = config[CONF_TYPE]
    min_value, max_value, step = RANGES[number_type]
    var = await number.new_number(config, min_value=min_value, max_value=max_value, step=step)
    await cg.register_component(var, config)
    cg.add(var.set_number_type(TYPES[number_type]))

    if number_type in ("travel_time_open", "travel_time_close"):
        cover_var = await cg.get_variable(config[CONF_COVER_ID])
        cg.add(var.set_cover(cover_var))
    elif number_type == "status_refresh_interval":
        device = await get_device(config)
        cg.add(var.set_device(device))
    else:
        light_var = await cg.get_variable(config[CONF_LIGHT_ID])
        cg.add(var.set_light(light_var))
