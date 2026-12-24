"""Runs the real worker on the chip against a simulated car, because QEMU has no Bluetooth."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components.tesla_ble import CONF_TESLA_BLE_ID, TeslaBLE
from esphome.const import CONF_ID

DEPENDENCIES = ["tesla_ble"]

SelfTest = cg.esphome_ns.namespace("tesla_ble_selftest").class_("SelfTest", cg.Component)
CONFIG_SCHEMA = cv.Schema(
    {cv.GenerateID(): cv.declare_id(SelfTest), cv.GenerateID(CONF_TESLA_BLE_ID): cv.use_id(TeslaBLE)}
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    hub = await cg.get_variable(config[CONF_TESLA_BLE_ID])
    await cg.register_component(cg.new_Pvariable(config[CONF_ID], hub), config)
