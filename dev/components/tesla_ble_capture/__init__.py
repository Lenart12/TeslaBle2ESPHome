"""Sends every decrypted reply of the car to the log, for capture.py. Only for development."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_ID

DEPENDENCIES = ["tesla_ble"]

Capture = cg.esphome_ns.namespace("tesla_ble_capture").class_("Capture", cg.Component)
CONFIG_SCHEMA = cv.Schema({cv.GenerateID(): cv.declare_id(Capture)}).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    cg.add_build_flag("-Wl,--wrap=pb_decode")
    await cg.register_component(cg.new_Pvariable(config[CONF_ID]), config)
