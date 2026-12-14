import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_UPDATE_INTERVAL,
    DEVICE_CLASS_DURATION,
    DEVICE_CLASS_SIGNAL_STRENGTH,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_DECIBEL,
    UNIT_DECIBEL_MILLIWATT,
    UNIT_SECOND,
)

from . import MeshCoreComponent

DEPENDENCIES = ["meshcore"]

CONF_MESHCORE_ID = "meshcore_id"

# key: (index in MeshCoreComponent::StatSensor, schema); the values of the repeater status
_counter = dict(
    accuracy_decimals=0,
    state_class=STATE_CLASS_TOTAL_INCREASING,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)
_airtime = dict(
    unit_of_measurement=UNIT_SECOND,
    accuracy_decimals=0,
    device_class=DEVICE_CLASS_DURATION,
    state_class=STATE_CLASS_TOTAL_INCREASING,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)
_dbm = dict(
    unit_of_measurement=UNIT_DECIBEL_MILLIWATT,
    accuracy_decimals=0,
    device_class=DEVICE_CLASS_SIGNAL_STRENGTH,
    state_class=STATE_CLASS_MEASUREMENT,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)
STATS = {
    # noise floor while nothing comes in (measured as upstream)
    "noise_floor": (0, _dbm),
    # RSSI / SNR of the last packet received
    "last_rssi": (1, _dbm),
    "last_snr": (
        2,
        dict(
            unit_of_measurement=UNIT_DECIBEL,
            accuracy_decimals=2,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    ),
    "packets_received": (3, _counter),
    "packets_sent": (4, _counter),
    # packets lost to a bad header or CRC
    "recv_errors": (5, _counter),
    # packets heard again (other repeaters' copies)
    "flood_dups": (6, _counter),
    "direct_dups": (7, _counter),
    "tx_airtime": (8, _airtime),
    "rx_airtime": (9, _airtime),
    # packets waiting to be sent
    "tx_queue": (
        10,
        dict(accuracy_decimals=0, state_class=STATE_CLASS_MEASUREMENT, entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
    ),
}

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MESHCORE_ID): cv.use_id(MeshCoreComponent),
        cv.Optional(CONF_UPDATE_INTERVAL, default="60s"): cv.positive_time_period_milliseconds,
        **{cv.Optional(key): sensor.sensor_schema(**kw) for key, (_, kw) in STATS.items()},
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_MESHCORE_ID])
    cg.add(parent.set_sensor_interval(config[CONF_UPDATE_INTERVAL].total_milliseconds))
    for key, (index, _) in STATS.items():
        if conf := config.get(key):
            cg.add(parent.set_stat_sensor(index, await sensor.new_sensor(conf)))
