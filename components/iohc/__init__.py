"""Somfy IO (io-homecontrol) radio component.

Thin ESPHome wrapper around a vendored port of
https://github.com/rspaargaren/iohomecontrol (Apache-2.0), itself building on
https://github.com/Velocet/iown-homecontrol's protocol documentation. The
other files in this same directory are the ported radio/protocol files
(flat layout required - see iohc.h for why) - see iohc_board_config.h for pin
mapping and why it deliberately does NOT reuse upstream's own "LILYGO" pin
block (it lists the wrong reset pin for this exact board revision).

All pins/frequencies are fixed in iohc_board_config.h (matching upstream's own
compile-time-constant approach) rather than exposed as YAML options.
"""

import re

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_ID

CODEOWNERS = ["@danielpetrovic"]
MULTI_CONF = False

iohc_ns = cg.esphome_ns.namespace("iohc")
IOHCComponent = iohc_ns.class_("IOHCComponent", cg.Component)

CONF_CONTROLLER_ADDRESS = "controller_address"
CONF_SYSTEM_KEY = "system_key"
CONF_PAIRING_DISCOVERY_LISTEN_CHANNELS = "pairing_discovery_listen_channels"
CONF_PAIRING_DISCOVERY_SEND_CHANNELS = "pairing_discovery_send_channels"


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


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(IOHCComponent),
        # This bridge's own 2W controller identity (the role a hub such as
        # a TaHoma plays, see iohc_controller2w.h): one shared identity for
        # the whole bridge, unlike each cover's own per-motor node/key.
        # Optional: set it from YAML/secrets.yaml instead of a randomly
        # generated one that only lives in this board's own flash, so a
        # replacement board flashed with the same
        # controller_address/system_key keeps every Two-Way motor paired.
        # Set it before pairing any motor with Program (2W); changing it
        # afterwards unpairs them all. Leave unset to generate a random
        # identity on the board. controller_address = 6 hex chars (3
        # bytes), system_key = 32 hex chars (16 bytes, AES-128).
        cv.Optional(CONF_CONTROLLER_ADDRESS, default=""): validate_hex_string(6),
        cv.Optional(CONF_SYSTEM_KEY, default=""): cv.sensitive(validate_hex_string(32)),
        # Discover & Pair channels, laberning/home_io_control's tuning keys of
        # the same names and values. The defaults suit every motor seen so
        # far; `all` is for a motor that never answers discovery: listen on
        # all three channels during the wait, or send the three attempts on
        # 868.95, 868.25 and 869.85 MHz in turn.
        cv.Optional(CONF_PAIRING_DISCOVERY_LISTEN_CHANNELS, default="skip_request"): cv.one_of(
            "skip_request", "all", lower=True
        ),
        cv.Optional(CONF_PAIRING_DISCOVERY_SEND_CHANNELS, default="request"): cv.one_of(
            "request", "all", lower=True
        ),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    if config[CONF_CONTROLLER_ADDRESS]:
        cg.add(var.set_fixed_controller_address(config[CONF_CONTROLLER_ADDRESS]))
    if config[CONF_SYSTEM_KEY]:
        cg.add(var.set_fixed_system_key(config[CONF_SYSTEM_KEY]))
    if config[CONF_PAIRING_DISCOVERY_LISTEN_CHANNELS] == "all":
        cg.add(var.controller2w().set_discovery_listen_all_channels(True))
    if config[CONF_PAIRING_DISCOVERY_SEND_CHANNELS] == "all":
        cg.add(var.controller2w().set_discovery_send_all_channels(True))
