import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_UPDATE_INTERVAL,
    DEVICE_CLASS_SIGNAL_STRENGTH,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    UNIT_DECIBEL_MILLIWATT,
)

from . import MeshCoreComponent

DEPENDENCIES = ["meshcore"]

CONF_MESHCORE_ID = "meshcore_id"
CONF_NOISE_FLOOR = "noise_floor"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MESHCORE_ID): cv.use_id(MeshCoreComponent),
        # the radio's noise floor while nothing comes in, as upstream (repeater status "noise floor")
        cv.Optional(CONF_NOISE_FLOOR): sensor.sensor_schema(
            unit_of_measurement=UNIT_DECIBEL_MILLIWATT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_SIGNAL_STRENGTH,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_UPDATE_INTERVAL, default="60s"): cv.positive_time_period_milliseconds,
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_MESHCORE_ID])
    if conf := config.get(CONF_NOISE_FLOOR):
        sens = await sensor.new_sensor(conf)
        cg.add(parent.set_noise_floor_sensor(sens, config[CONF_UPDATE_INTERVAL].total_milliseconds))
