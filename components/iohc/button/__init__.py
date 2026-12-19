"""Somfy IO (io-homecontrol) command button.

Triggers Add/Pair/Remove/My/Identify against one specific cover's bonded
virtual remote identity (IOHC::IOHCRemote1W) - see iohc_remote1w.h for what
each of these actually transmits. This is deliberately a separate button
entity rather than an automatic action: Add/Remove write bonding state to
the real motor and should only ever fire when the user means it to.
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import button
from esphome.const import CONF_ID, CONF_TYPE

from .. import device_id_schema, get_device, iohc_ns, validate_one_device

CODEOWNERS = ["@danielpetrovic"]
DEPENDENCIES = ["iohc"]

IOHCPairButton = iohc_ns.class_("IOHCPairButton", button.Button, cg.Component)

# IOHC::RemoteButton lives in the global "IOHC" namespace (iohc_remote1w.h),
# not esphome::iohc - a separate C++ namespace from this component's own
# esphome::iohc, so it needs its own MockObj reference here.
remote_button_ns = cg.global_ns.namespace("IOHC")
RemoteButton = remote_button_ns.enum("RemoteButton", is_class=True)

TYPES = {
    "prog": RemoteButton.Prog,
    "add": RemoteButton.Add,
    "pair": RemoteButton.Pair,
    "remove": RemoteButton.Remove,
    "my": RemoteButton.Vent,
    "identify": RemoteButton.Identify,
    "start_identify": RemoteButton.StartIdentify,
    "stop_identify": RemoteButton.StopIdentify,
    # This bridge's own 2W pairing (IOHC::IOHCController2W) - NOT a 1W
    # wire command, see the RemoteButton::Prog2W enum comment.
    "prog2w": RemoteButton.Prog2W,
    # Reprograms the motor's own stored My position - see the
    # RemoteButton::SetMy enum comment for the full picture.
    "set_my": RemoteButton.SetMy,
}

CONFIG_SCHEMA = cv.All(
    button.button_schema(IOHCPairButton)
    .extend(device_id_schema())
    .extend({cv.Required(CONF_TYPE): cv.enum(TYPES, lower=True)})
    .extend(cv.COMPONENT_SCHEMA),
    validate_one_device,
)


async def to_code(config):
    var = await button.new_button(config)
    await cg.register_component(var, config)

    device = await get_device(config)
    cg.add(var.set_device(device))
    cg.add(var.set_button_type(config[CONF_TYPE]))
