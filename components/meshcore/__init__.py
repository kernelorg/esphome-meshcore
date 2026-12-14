"""ESPHome external component: a MeshCore node on the ESPHome sx126x radio.

The MeshCore stack itself (libs/MeshCore/src) is upstream code, unmodified; libs/MeshCore/compat
implements the Arduino/Crypto calls it makes on ESP-IDF, so the node runs on the esp-idf framework
next to Ethernet, MQTT and the rest of ESPHome.
"""

import base64
import hashlib
import logging
import time
from pathlib import Path

from esphome import automation
import esphome.codegen as cg
from esphome.components import sensor, sx126x
import esphome.config_validation as cv
from esphome.const import CONF_CHANNEL, CONF_ID, CONF_KEY, CONF_NAME, CONF_TRIGGER_ID
from esphome.core import CORE, ID

CODEOWNERS = ["@kernelorg"]
DEPENDENCIES = ["sx126x"]
AUTO_LOAD = ["network"]

CONF_RADIO = "radio"
CONF_ROLE = "role"
CONF_LATITUDE = "latitude"
CONF_LONGITUDE = "longitude"
CONF_PRIVATE_KEY = "private_key"
CONF_ADVERT_INTERVAL = "advert_interval"
CONF_AIRTIME_FACTOR = "airtime_factor"
CONF_CHANNELS = "channels"
CONF_MAX_CONTACTS = "max_contacts"
CONF_ON_MESSAGE = "on_message"
CONF_TO = "to"
CONF_TEXT = "text"
CONF_FLOOD = "flood"
CONF_TCP_PORT = "tcp_port"
CONF_BATTERY_VOLTAGE = "battery_voltage"
CONF_BLE = "ble"
CONF_EXTERNAL_POWER = "external_power"
CONF_CLIENT_REPEAT = "client_repeat"
CONF_PATH_HASH_SIZE = "path_hash_size"
CONF_REGIONS = "regions"
CONF_FLOOD = "flood"
CONF_UNSCOPED_FLOOD = "unscoped_flood"
CONF_DEFAULT_SCOPE = "default_scope"
CONF_OWNER_INFO = "owner_info"
CONF_LOOP_DETECT = "loop_detect"
CONF_RX_BOOSTED_GAIN = "rx_boosted_gain"
CONF_FLOOD_MAX = "flood_max"
CONF_FLOOD_MAX_UNSCOPED = "flood_max_unscoped"
CONF_FLOOD_MAX_ADVERT = "flood_max_advert"
LOOP_DETECT = {"off": 0, "minimal": 1, "moderate": 2, "strict": 3}


def _region_name(value):
    """A public region name as upstream (letters, digits, '-'; an optional leading '#', not stored)."""
    value = cv.string_strict(value)
    name = value[1:] if value.startswith("#") else value
    if not 1 <= len(name.encode()) <= 30:
        raise cv.Invalid("region names have 1 to 30 bytes")
    if name.startswith("$"):
        raise cv.Invalid("private regions ($name) are not supported")
    if name != name.lower():
        _LOGGER.warning(
            "Region %r has capital letters: the MeshCore apps use lower case names, and the scope key "
            "depends on the case (%r is another region)",
            name,
            name.lower(),
        )
    for ch in name:
        if not (ch == "-" or ch.isdigit() or ord(ch) >= ord("A")):  # as upstream RegionMap::is_name_char
            raise cv.Invalid(f"invalid character {ch!r} in region name {value!r}")
    return name


REGION_SCHEMA = cv.Any(
    cv.All(_region_name, lambda v: {CONF_NAME: v, CONF_FLOOD: True}),
    cv.Schema({cv.Required(CONF_NAME): _region_name, cv.Optional(CONF_FLOOD, default=True): cv.boolean}),
)


def _unique_regions(regions):
    names = [r[CONF_NAME] for r in regions]
    if len(names) != len(set(names)):
        raise cv.Invalid("region names must be unique")
    return regions
CONF_PRIVATE_KEY_EXPORT = "private_key_export"
CONF_TELEMETRY_BASE = "telemetry_base"
CONF_TELEMETRY_LOCATION = "telemetry_location"
TELEMETRY_MODES = {"deny": 0, "favourites": 1, "all": 2}
CONF_TELEMETRY_ENVIRONMENT = "telemetry_environment"
CONF_TELEMETRY_SENSORS = "telemetry_sensors"
CONF_SENSOR = "sensor"
CONF_TYPE = "type"
# Cayenne LPP types for telemetry_sensors (values in these units; scaling as the apps' decoders)
LPP_TYPES = {
    "digital_input": 0,  # 0 / 1
    "analog_input": 2,  # 0.01, signed
    "generic": 100,  # unsigned integer
    "illuminance": 101,  # lx
    "presence": 102,  # 0 / 1
    "temperature": 103,  # °C, 0.1
    "humidity": 104,  # %, 0.5
    "pressure": 115,  # hPa, 0.1
    "voltage": 116,  # V, 0.01
    "current": 117,  # A, 0.001
    "frequency": 118,  # Hz
    "percentage": 120,  # %
    "altitude": 121,  # m, signed
    "load": 122,  # kg, 0.001, signed
    "concentration": 125,  # ppm
    "power": 128,  # W
    "distance": 130,  # m, 0.001
    "energy": 131,  # kWh, 0.001
    "direction": 132,  # °
    "switch": 142,  # 0 / 1
}
TELEMETRY_SENSOR_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_SENSOR): cv.use_id(sensor.Sensor),
        cv.Required(CONF_TYPE): cv.one_of(*LPP_TYPES, lower=True),
        # LPP channel: 1 is the node itself (battery, position); a sensor without one gets the channel
        # after the highest so far (from 2), as upstream. Values of one device may share a channel.
        cv.Optional(CONF_CHANNEL): cv.int_range(min=2, max=255),
    }
)


def _telemetry_channels(sensors):
    """A sensor without a channel gets the one after the highest so far (from 2), as upstream numbers
    its sensors; give the same channel to values of one device."""
    highest = 1
    seen = set()
    out = []
    for s in sensors:
        s = dict(s)
        if CONF_CHANNEL not in s:
            if highest >= 255:
                raise cv.Invalid("telemetry_sensors: no free LPP channel left")
            s[CONF_CHANNEL] = highest + 1
        highest = max(highest, s[CONF_CHANNEL])
        key = (s[CONF_CHANNEL], s[CONF_TYPE])
        if key in seen:
            raise cv.Invalid(f"telemetry_sensors: two '{s[CONF_TYPE]}' values on channel {s[CONF_CHANNEL]}")
        seen.add(key)
        out.append(s)
    return out
CONF_ADMIN_PASSWORD = "admin_password"
CONF_GUEST_PASSWORD = "guest_password"
CONF_READONLY_PASSWORD = "readonly_password"
CONF_PIN = "pin"

_LOGGER = logging.getLogger(__name__)

MAX_CHANNELS = 255  # the app gets the channel count in one byte
CONF_MAX_CHANNELS = "max_channels"
MESHCORE_SYNC_VALUE = [0x14, 0x24]  # SX126x registers for LoRa sync word 0x12 (private)
PUBLIC_CHANNEL_KEY = "izOH6cXN6mrJ5e26oRXNcg=="  # MeshCore "Public" channel

meshcore_ns = cg.esphome_ns.namespace("meshcore")
MeshCoreComponent = meshcore_ns.class_("MeshCoreComponent", cg.Component)
Role = meshcore_ns.enum("Role")
ROLES = {"client": Role.ROLE_CLIENT, "repeater": Role.ROLE_REPEATER}
SendMessageAction = meshcore_ns.class_("SendMessageAction", automation.Action)
SendAdvertAction = meshcore_ns.class_("SendAdvertAction", automation.Action)
MessageTrigger = meshcore_ns.class_(
    "MessageTrigger", automation.Trigger.template(cg.std_string, cg.std_string, cg.std_string)
)

LIB_DIR = Path(__file__).resolve().parent.parent.parent / "libs" / "MeshCore"


def _private_key(value):
    """64-byte Ed25519 private key (MeshCore's expanded form), optionally followed by the 32-byte public key."""
    value = cv.string_strict(value).strip().replace(" ", "").replace(":", "")
    try:
        raw = bytes.fromhex(value)
    except ValueError as err:
        raise cv.Invalid("private_key must be hex") from err
    if len(raw) not in (64, 96):
        raise cv.Invalid(f"private_key must be 64 or 96 bytes (128 or 192 hex digits), got {len(raw)}")
    return list(raw)


def _channel_key(config):
    """Channel secret: explicit base64/hex key, MeshCore's Public key, or a hashtag channel's derived key."""
    name = config[CONF_NAME]
    key = config.get(CONF_KEY)
    if key is None:
        if name.startswith("#"):
            # hashtag channels: the first 16 bytes of SHA-256 over the name, as the MeshCore apps do
            config[CONF_KEY] = list(hashlib.sha256(name.encode()).digest()[:16])
            return config
        if name == "Public":
            key = PUBLIC_CHANNEL_KEY
        else:
            raise cv.Invalid(f"channel '{name}' needs a key (only 'Public' and '#hashtag' channels have one)")
    raw = None
    try:
        raw = bytes.fromhex(key)
    except ValueError:
        try:
            raw = base64.b64decode(key, validate=True)
        except ValueError as err:
            raise cv.Invalid(f"channel '{name}': key must be base64 or hex") from err
    if len(raw) not in (16, 32):
        raise cv.Invalid(f"channel '{name}': key must be 16 or 32 bytes, got {len(raw)}")
    config[CONF_KEY] = list(raw)
    return config


CHANNEL_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.Required(CONF_NAME): cv.All(cv.string_strict, cv.Length(min=1, max=31)),
            cv.Optional(CONF_KEY): cv.string_strict,
        }
    ),
    _channel_key,
)


def _unique_channels(channels):
    names = [c[CONF_NAME] for c in channels]
    if len(names) != len(set(names)):
        raise cv.Invalid("channel names must be unique")
    return channels


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(MeshCoreComponent),
        cv.Required(CONF_RADIO): cv.use_id(sx126x.SX126x),
        cv.Required(CONF_NAME): cv.All(cv.string_strict, cv.Length(min=1, max=31)),
        cv.Optional(CONF_ROLE, default="client"): cv.enum(ROLES, lower=True),
        cv.Inclusive(CONF_LATITUDE, "position"): cv.float_range(min=-90, max=90),
        cv.Inclusive(CONF_LONGITUDE, "position"): cv.float_range(min=-180, max=180),
        cv.Optional(CONF_PRIVATE_KEY): _private_key,
        cv.Optional(CONF_ADVERT_INTERVAL, default="12h"): cv.Any(
            cv.one_of("never", lower=True), cv.positive_time_period_milliseconds
        ),
        cv.Optional(CONF_AIRTIME_FACTOR, default=1.0): cv.float_range(min=0.0, max=9.0),
        # the app gets max_contacts / 2 in one byte; ~185 bytes of RAM (PSRAM if present) and 147 bytes of NVS each
        cv.Optional(CONF_MAX_CONTACTS, default=100): cv.int_range(min=4, max=500),
        # channel slots; YAML channels take the first ones, the app may fill the rest (kept in NVS)
        cv.Optional(CONF_MAX_CHANNELS, default=40): cv.int_range(min=1, max=MAX_CHANNELS),
        cv.Optional(CONF_CHANNELS, default=[{CONF_NAME: "Public"}]): cv.All(
            cv.ensure_list(CHANNEL_SCHEMA), cv.Length(max=MAX_CHANNELS), _unique_channels
        ),
        cv.Optional(CONF_TCP_PORT): cv.port,
        # repeater role: logins over the air (as MeshCore's simple_repeater, max 15 characters)
        cv.Optional(CONF_ADMIN_PASSWORD): cv.All(cv.string_strict, cv.Length(min=1, max=15)),
        cv.Optional(CONF_GUEST_PASSWORD): cv.All(cv.string, cv.Length(max=15)),
        # read-only login (upstream ro.password): guest plus the sensors in telemetry
        cv.Optional(CONF_READONLY_PASSWORD): cv.All(cv.string_strict, cv.Length(min=1, max=15)),
        cv.Optional(CONF_BATTERY_VOLTAGE): cv.use_id(sensor.Sensor),
        # no battery: report a full cell (4.2 V, 100%) instead of 0 mV, which apps show as empty
        cv.Optional(CONF_EXTERNAL_POWER, default=False): cv.boolean,
        # role client: also forward other nodes' packets, on the sx126x frequency (upstream allows it only on
        # 433.000 / 869.495 / 918.000 MHz, which the app can switch to); the app's setting is kept in NVS
        cv.Optional(CONF_CLIENT_REPEAT, default=False): cv.boolean,
        # bytes per repeater hash in the paths of flood packets this node starts (upstream path.hash.mode + 1);
        # the app may change it on a client (kept in NVS)
        cv.Optional(CONF_PATH_HASH_SIZE, default=1): cv.int_range(min=1, max=3),
        # SX126x RX boosted gain (better sensitivity, ~0.6 mA more while receiving); default as upstream: on for
        # a repeater, off for a client. Needs the sx126x busy_pin.
        cv.Optional(CONF_RX_BOOSTED_GAIN): cv.boolean,
        # repeater regions (upstream "region"): flood packets scoped to a region are forwarded only for the
        # regions listed with flood: true; without regions every flood is forwarded
        cv.Optional(CONF_REGIONS): cv.All(cv.ensure_list(REGION_SCHEMA), cv.Length(min=1, max=32), _unique_regions),
        # with regions: forward floods without a scope (region "*")
        cv.Optional(CONF_UNSCOPED_FLOOD): cv.boolean,
        # scope of the flood packets the node starts (adverts, replies, the app's messages); the app may change it
        cv.Optional(CONF_DEFAULT_SCOPE): _region_name,
        # repeater: owner info for the apps (upstream owner.info; '|' is a new line)
        cv.Optional(CONF_OWNER_INFO): cv.All(cv.string, cv.Length(max=119)),
        # forwarding (repeater, client_repeat), as upstream loop.detect: drop a flood that already passed this
        # node more often than allowed (minimal: 4 times with 1-byte hashes, 2 with 2-byte, 1 with 3-byte)
        cv.Optional(CONF_LOOP_DETECT, default="minimal"): cv.one_of(*LOOP_DETECT, lower=True),
        # forwarding, as upstream flood.max / flood.max.unscoped / flood.max.advert: hops after which a flood
        # (any / without a scope / an advert) is no longer forwarded
        cv.Optional(CONF_FLOOD_MAX, default=64): cv.int_range(min=0, max=64),
        cv.Optional(CONF_FLOOD_MAX_UNSCOPED, default=64): cv.int_range(min=0, max=64),
        cv.Optional(CONF_FLOOD_MAX_ADVERT, default=8): cv.int_range(min=0, max=64),
        # let the app read the private key (upstream ENABLE_PRIVATE_KEY_EXPORT), e.g. for the Home Assistant
        # integration's MQTT auth tokens (LetsMesh); anyone reaching the TCP port can then read it
        cv.Optional(CONF_PRIVATE_KEY_EXPORT, default=False): cv.boolean,
        # who gets this node's telemetry on request (battery; position), as the companion's settings
        cv.Optional(CONF_TELEMETRY_BASE, default="all"): cv.one_of(*TELEMETRY_MODES, lower=True),
        cv.Optional(CONF_TELEMETRY_LOCATION, default="deny"): cv.one_of(*TELEMETRY_MODES, lower=True),
        # who gets telemetry_sensors (clients; a repeater sends them to logged-in admins, as upstream)
        cv.Optional(CONF_TELEMETRY_ENVIRONMENT, default="all"): cv.one_of(*TELEMETRY_MODES, lower=True),
        cv.Optional(CONF_TELEMETRY_SENSORS, default=[]): cv.All(
            cv.ensure_list(TELEMETRY_SENSOR_SCHEMA), cv.Length(max=24), _telemetry_channels
        ),
        cv.Optional(CONF_BLE): cv.Schema(
            {
                cv.Optional(CONF_NAME): cv.All(cv.string_strict, cv.Length(min=1, max=29)),
                cv.Optional(CONF_PIN, default=123456): cv.int_range(min=100000, max=999999),
            }
        ),
        cv.Optional(CONF_ON_MESSAGE): automation.validate_automation(
            {cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(MessageTrigger)}
        ),
    }
).extend(cv.COMPONENT_SCHEMA)


def _consume_sockets(config):
    """Declare the app TCP sockets, so ESPHome sizes lwIP for them (listen, client, a replacing client)."""
    if CONF_TCP_PORT not in config:
        return config
    try:
        from esphome.components import socket as esp_socket

        consume, kind = esp_socket.consume_sockets, esp_socket.SocketType
    except (ImportError, AttributeError):  # older ESPHome: fixed socket limit
        return config
    consume(1, "meshcore_app", kind.TCP_LISTEN)(config)
    consume(2, "meshcore_app", kind.TCP)(config)
    return config


CONFIG_SCHEMA = cv.All(CONFIG_SCHEMA, _consume_sockets, lambda c: _channels_fit(c))


def _final_validate(config):
    import esphome.final_validate as fv

    full = fv.full_config.get()
    if CONF_TCP_PORT in config and not any(k in full for k in ("wifi", "ethernet", "openthread")):
        raise cv.Invalid("tcp_port needs a network component (wifi: or ethernet:)")
    passwords = [k for k in (CONF_ADMIN_PASSWORD, CONF_GUEST_PASSWORD, CONF_READONLY_PASSWORD) if k in config]
    if passwords and config[CONF_ROLE] != "repeater":
        raise cv.Invalid("admin_password / guest_password / readonly_password need role: repeater")
    values = [config[k] for k in passwords if config[k] != ""]
    if len(values) != len(set(values)):
        raise cv.Invalid("admin_password, guest_password and readonly_password must differ")
    for key in (CONF_REGIONS, CONF_UNSCOPED_FLOOD, CONF_OWNER_INFO):
        if key in config and config[CONF_ROLE] != "repeater":
            raise cv.Invalid(f"{key} needs role: repeater")
    if CONF_UNSCOPED_FLOOD in config and CONF_REGIONS not in config:
        raise cv.Invalid("unscoped_flood needs regions (without them every flood is forwarded)")
    if config[CONF_CLIENT_REPEAT] and config[CONF_ROLE] == "repeater":
        raise cv.Invalid("client_repeat is for role: client (a repeater always forwards)")
    if CONF_BLE in config and any(k in full for k in ("esp32_ble", "esp32_ble_tracker", "esp32_ble_server")):
        raise cv.Invalid("meshcore ble uses its own NimBLE stack and cannot run next to esp32_ble components")
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


def _channels_fit(config):
    if len(config[CONF_CHANNELS]) > config[CONF_MAX_CHANNELS]:
        raise cv.Invalid(f"{len(config[CONF_CHANNELS])} channels do not fit max_channels {config[CONF_MAX_CHANNELS]}")
    return config


def _radio_conf(radio_id):
    confs = CORE.config.get("sx126x", [])
    for conf in confs if isinstance(confs, list) else [confs]:
        if conf.get(CONF_ID) == radio_id:
            return conf
    return None


def _lora_params(radio_id):
    """SF, bandwidth (Hz), coding rate (5..8) and preamble of the radio, for airtime estimates."""
    confs = CORE.config.get("sx126x", [])
    for conf in confs if isinstance(confs, list) else [confs]:
        if conf.get(CONF_ID) != radio_id:
            continue
        if [int(b) for b in conf.get("sync_value", [])] != MESHCORE_SYNC_VALUE:
            _LOGGER.warning(
                "meshcore: sx126x '%s' sync_value is not [0x14, 0x24]; MeshCore nodes will not hear it",
                radio_id,
            )
        try:
            sf = int(conf["spreading_factor"])
            bw = float(str(conf["bandwidth"]).replace("kHz", "").replace("_", ".")) * 1000
            cr = int(str(conf.get("coding_rate", "CR_4_5"))[-1])
            pre = int(conf.get("preamble_size", 8)) or 8
        except (KeyError, ValueError):
            return None
        return sf, int(bw), cr, pre
    return None


def _radio_info(radio_id):
    """Frequency (Hz) and TX power (dBm) of the radio, reported to the app."""
    confs = CORE.config.get("sx126x", [])
    for conf in confs if isinstance(confs, list) else [confs]:
        if conf.get(CONF_ID) == radio_id:
            return int(conf.get("frequency", 869618000)), int(conf.get("pa_power", 22))
    return None


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    radio = await cg.get_variable(config[CONF_RADIO])
    cg.add(var.set_radio(radio))
    if params := _lora_params(config[CONF_RADIO]):
        cg.add(var.set_lora_params(*params))
    if info := _radio_info(config[CONF_RADIO]):
        cg.add(var.set_radio_info(*info))
    if conf := _radio_conf(config[CONF_RADIO]):
        # the chip's BUSY pin (shared with sx126x, read only): sends without blocking the loop
        if "busy_pin" in conf:
            busy = dict(conf["busy_pin"])
            old_id = busy[CONF_ID]
            busy[CONF_ID] = ID(f"{config[CONF_ID].id}_radio_busy", is_declaration=True, type=old_id.type)
            cg.add(var.set_radio_busy_pin(await cg.gpio_pin_expression(busy)))
            cg.add(var.set_rx_boosted_gain(config.get(CONF_RX_BOOSTED_GAIN, config[CONF_ROLE] == "repeater")))
        elif config.get(CONF_RX_BOOSTED_GAIN):
            raise cv.Invalid("rx_boosted_gain needs the sx126x busy_pin")
        cg.add(var.set_radio_crc(bool(conf.get("crc_enable", False))))
        if int(conf.get("payload_length", 0) or 0) != 0:
            raise cv.Invalid("meshcore needs the sx126x variable packet length (no payload_length)")
    cg.add(var.set_path_hash_size(config[CONF_PATH_HASH_SIZE]))
    for region in config.get(CONF_REGIONS, []):
        cg.add(var.add_region(region[CONF_NAME], region[CONF_FLOOD]))
    cg.add(var.set_unscoped_flood(config.get(CONF_UNSCOPED_FLOOD, True)))
    if CONF_DEFAULT_SCOPE in config:
        cg.add(var.set_default_scope(config[CONF_DEFAULT_SCOPE]))
    if CONF_OWNER_INFO in config:
        cg.add(var.set_owner_info(config[CONF_OWNER_INFO].replace("|", "\n")))
    cg.add(var.set_loop_detect(LOOP_DETECT[config[CONF_LOOP_DETECT]]))
    cg.add(
        var.set_flood_max(config[CONF_FLOOD_MAX], config[CONF_FLOOD_MAX_UNSCOPED], config[CONF_FLOOD_MAX_ADVERT])
    )
    if CONF_TCP_PORT in config:
        cg.add(var.set_tcp_port(config[CONF_TCP_PORT]))
    if any(k in config for k in (CONF_ADMIN_PASSWORD, CONF_GUEST_PASSWORD, CONF_READONLY_PASSWORD)):
        cg.add(
            var.set_passwords(
                config.get(CONF_ADMIN_PASSWORD, ""),
                config.get(CONF_GUEST_PASSWORD, ""),
                CONF_GUEST_PASSWORD in config,
                config.get(CONF_READONLY_PASSWORD, ""),
            )
        )
    if (ble := config.get(CONF_BLE)) is not None:
        from esphome.components.esp32 import add_idf_sdkconfig_option, include_builtin_idf_component

        # the app looks for "MeshCore-..." devices, as upstream names them
        ble_name = ble.get(CONF_NAME) or ("MeshCore-" + config[CONF_NAME])[:29]
        cg.add_define("USE_MESHCORE_BLE")
        cg.add(var.set_ble(ble_name, ble[CONF_PIN]))
        include_builtin_idf_component("bt")
        for opt, val in (
            ("CONFIG_BT_ENABLED", True),
            ("CONFIG_BT_NIMBLE_ENABLED", True),
            ("CONFIG_BT_BLUEDROID_ENABLED", False),
            ("CONFIG_BT_CONTROLLER_ENABLED", True),
            ("CONFIG_BTDM_CTRL_MODE_BLE_ONLY", True),
            ("CONFIG_BTDM_CTRL_MODE_BR_EDR_ONLY", False),
            ("CONFIG_BTDM_CTRL_MODE_BTDM", False),
            ("CONFIG_BT_NIMBLE_ROLE_CENTRAL", False),
            ("CONFIG_BT_NIMBLE_ROLE_OBSERVER", False),
            ("CONFIG_BT_NIMBLE_ROLE_PERIPHERAL", True),
            ("CONFIG_BT_NIMBLE_ROLE_BROADCASTER", True),
            ("CONFIG_BT_NIMBLE_MAX_CONNECTIONS", 1),
            ("CONFIG_BT_NIMBLE_MAX_BONDS", 4),
            ("CONFIG_BT_NIMBLE_NVS_PERSIST", True),
            ("CONFIG_BT_NIMBLE_SM_SC", True),
            ("CONFIG_BT_NIMBLE_ATT_PREFERRED_MTU", 256),
            ("CONFIG_BT_NIMBLE_MEM_ALLOC_MODE_EXTERNAL", True),  # PSRAM when present: tested OK with Samsung
            # a sleeping controller loses phones that keep tight receive windows (Samsung): link timeouts
            ("CONFIG_BTDM_CTRL_MODEM_SLEEP", False),  # controller buffers must not be in PSRAM
        ):
            add_idf_sdkconfig_option(opt, val)
    cg.add(
        var.set_telemetry_modes(
            TELEMETRY_MODES[config[CONF_TELEMETRY_BASE]]
            | (TELEMETRY_MODES[config[CONF_TELEMETRY_LOCATION]] << 2)
            | (TELEMETRY_MODES[config[CONF_TELEMETRY_ENVIRONMENT]] << 4)
        )
    )
    if config[CONF_EXTERNAL_POWER]:
        cg.add(var.set_external_power(True))
    if config[CONF_CLIENT_REPEAT]:
        cg.add(var.set_client_repeat(True))
    if config[CONF_PRIVATE_KEY_EXPORT]:
        cg.add(var.set_private_key_export(True))
    for t in config[CONF_TELEMETRY_SENSORS]:
        sens = await cg.get_variable(t[CONF_SENSOR])
        cg.add(var.add_telemetry_sensor(sens, LPP_TYPES[t[CONF_TYPE]], t[CONF_CHANNEL]))
    if CONF_BATTERY_VOLTAGE in config:
        cg.add(var.set_battery_sensor(await cg.get_variable(config[CONF_BATTERY_VOLTAGE])))

    cg.add(var.set_node_name(config[CONF_NAME]))
    cg.add(var.set_role(config[CONF_ROLE]))
    if CONF_LATITUDE in config:
        cg.add(var.set_position(config[CONF_LATITUDE], config[CONF_LONGITUDE]))
    if CONF_PRIVATE_KEY in config:
        cg.add(var.set_private_key(config[CONF_PRIVATE_KEY]))
    interval = config[CONF_ADVERT_INTERVAL]
    cg.add(var.set_advert_interval(0 if interval == "never" else interval.total_milliseconds))
    cg.add(var.set_airtime_factor(config[CONF_AIRTIME_FACTOR]))
    cg.add(var.set_build_time(int(time.time())))  # clock base when no time source has set the clock
    # build date as upstream reports it to the apps ("29 Nov 2026"), independent of the locale
    t = time.gmtime()
    month = "Jan Feb Mar Apr May Jun Jul Aug Sep Oct Nov Dec".split()[t.tm_mon - 1]
    cg.add_define("MESHCORE_BUILD_DATE", f"{t.tm_mday} {month} {t.tm_year}")
    for ch in config[CONF_CHANNELS]:
        cg.add(var.add_channel(ch[CONF_NAME], ch[CONF_KEY]))

    for conf in config.get(CONF_ON_MESSAGE, []):
        trigger = cg.new_Pvariable(conf[CONF_TRIGGER_ID], var)
        await automation.build_automation(
            trigger,
            [(cg.std_string, "sender"), (cg.std_string, "channel"), (cg.std_string, "text")],
            conf,
        )

    # MeshCore sources as a local library (its library.json exports the src, compat and ed25519
    # include dirs); the table sizes are global defines so both sides agree on the class layout.
    cg.add_library("MeshCore-ESPHome", None, f"symlink://{LIB_DIR}")
    cg.add_build_flag(f"-DMAX_CONTACTS={config[CONF_MAX_CONTACTS]}")
    cg.add_build_flag(f"-DMAX_GROUP_CHANNELS={config[CONF_MAX_CHANNELS]}")


@automation.register_action(
    "meshcore.send_message",
    SendMessageAction,
    cv.Schema(
        {
            cv.GenerateID(): cv.use_id(MeshCoreComponent),
            cv.Required(CONF_TEXT): cv.templatable(cv.string),
            cv.Exclusive(CONF_TO, "dest"): cv.templatable(cv.string),
            cv.Exclusive(CONF_CHANNEL, "dest"): cv.templatable(cv.string),
        }
    ),
    synchronous=True,
)
async def send_message_to_code(config, action_id, template_arg, args):
    var = cg.new_Pvariable(action_id, template_arg)
    await cg.register_parented(var, config[CONF_ID])
    cg.add(var.set_text(await cg.templatable(config[CONF_TEXT], args, cg.std_string)))
    if CONF_TO in config:
        cg.add(var.set_to(await cg.templatable(config[CONF_TO], args, cg.std_string)))
    if CONF_CHANNEL in config:
        cg.add(var.set_channel(await cg.templatable(config[CONF_CHANNEL], args, cg.std_string)))
    return var


@automation.register_action(
    "meshcore.send_advert",
    SendAdvertAction,
    cv.Schema(
        {
            cv.GenerateID(): cv.use_id(MeshCoreComponent),
            cv.Optional(CONF_FLOOD, default=True): cv.templatable(cv.boolean),
        }
    ),
    synchronous=True,
)
async def send_advert_to_code(config, action_id, template_arg, args):
    var = cg.new_Pvariable(action_id, template_arg)
    await cg.register_parented(var, config[CONF_ID])
    cg.add(var.set_flood(await cg.templatable(config[CONF_FLOOD], args, bool)))
    return var
