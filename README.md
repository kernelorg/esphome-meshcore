# esphome-meshcore

ESPHome external component that runs a [MeshCore](https://github.com/meshcore-dev/MeshCore) node on an
ESP32 with an SX126x radio. It uses ESPHome's own `sx126x` component and the **esp-idf** framework, so
Ethernet, Wi-Fi, the Home Assistant API, OTA, MQTT and the rest of ESPHome work as usual.

The MeshCore stack is upstream code: `libs/MeshCore/src` holds the MeshCore core and chat helpers
unmodified (version in `libs/MeshCore/UPSTREAM`), and `libs/MeshCore/compat` implements the Arduino
and Crypto calls they make on ESP-IDF (`esp_timer`, FreeRTOS, mbedTLS).

## Features

- Chat node: adverts (name, type, position), contacts learned from adverts and kept in NVS, direct
  messages with ACKs and path learning, group channels (`Public`, `#hashtag`, private keys).
- Repeater: forwards flood and direct traffic; guest, read-only and admin logins over the air with status,
  telemetry, neighbours and a remote admin CLI.
- MeshCore app connection (companion protocol) over **TCP** and **Bluetooth LE**.
- ESPHome automations: `on_message` trigger, `meshcore.send_message` and `meshcore.send_advert` actions.
- Battery voltage from any ESPHome sensor; Wi-Fi switchable from the app.

## Examples

| File | Hardware | Use |
|---|---|---|
| [`examples/repeater-esp32-poe2.yaml`](examples/repeater-esp32-poe2.yaml) | Olimex ESP32-POE2 + Seeed Wio-SX1262, Ethernet/PoE | rooftop repeater with logins, app over TCP, Home Assistant entities |
| [`examples/client-esp32-ble.yaml`](examples/client-esp32-ble.yaml) | Waveshare ESP32 One + Seeed Wio-SX1262, battery | portable client for the phone app over Bluetooth, battery sensor, Wi-Fi on demand for OTA |

## Getting started

```yaml
esp32:
  framework:
    type: esp-idf

external_components:
  - source: github://kernelorg/esphome-meshcore@v7.3
    components: [meshcore]

time:
  - platform: sntp            # recommended: adverts and messages carry UNIX timestamps

sx126x:
  id: lora_radio
  # pins, TCXO and RF switch of your board, plus the radio settings below

meshcore:
  id: mc
  radio: lora_radio
  name: "My Node"
```

### Radio settings

MeshCore nodes only hear each other with the same LoRa settings. The EU/UK narrow preset:

```yaml
sx126x:
  modulation: LORA
  frequency: 869618000
  bandwidth: 62_5kHz
  spreading_factor: 8
  coding_rate: CR_4_5         # upstream default; use your local mesh's value (many use CR_4_8)
  preamble_size: 16
  sync_value: [0x14, 0x24]    # MeshCore's private sync word 0x12
  crc_enable: true
  rx_start: true
```

The build warns when `sync_value` is not MeshCore's. A radio runs either MeshCore or Meshtastic: the
two use different frequencies, bandwidths and sync words.

## Configuration

| Option | Default | Description |
|---|---|---|
| `radio` | required | id of the `sx126x` component |
| `name` | required | node name in adverts and as the sender of channel messages (max 31 bytes) |
| `role` | `client` | `client`, or `repeater`: forwards other nodes' packets and advertises as a repeater |
| `latitude`, `longitude` | — | position in adverts |
| `private_key` | generated | hex Ed25519 private key, 64 bytes (or 96: private + public). Without it a key is generated on first boot and kept in NVS |
| `advert_interval` | `12h` | how often a flood advert is sent; `never` sends only the one after boot |
| `airtime_factor` | `1.0` | MeshCore's TX airtime budget factor |
| `max_contacts` | `100` | contact table size (4–500); ~185 bytes of RAM each (PSRAM when present) and 147 bytes of NVS. Changing it clears the saved contacts |
| `max_channels` | `40` | channel slots (1–255); YAML channels take the first ones, the app may fill the rest |
| `channels` | `Public` | channels fixed in YAML, see [Channels](#channels) |
| `tcp_port` | — | MeshCore app over TCP (usually `5000`); needs `wifi:` or `ethernet:` |
| `ble` | — | MeshCore app over Bluetooth LE: `pin` (default `123456`), `name` (default `MeshCore-<name>`) |
| `admin_password` | — | `repeater` role: admin logins (max 15 characters) |
| `guest_password` | — | `repeater` role: guest logins; `""` lets anyone log in as guest |
| `readonly_password` | — | `repeater` role: read-only logins (upstream `ro.password`): as guest, plus the `telemetry_sensors`; the three passwords must differ |
| `battery_voltage` | — | id of a `sensor` with the battery voltage in V, reported to apps and in repeater status |
| `external_power` | `false` | no battery (mains, PoE): report a full cell (4.2 V, 100%) instead of 0 mV, which apps show as empty |
| `path_hash_size` | `1` | bytes per repeater hash in the paths of flood packets the node starts (1–3, upstream `path.hash.mode` + 1); larger hashes tell repeaters with the same first key byte apart, but repeaters with old firmware do not forward such packets. The app can change it on the node (kept in NVS) |
| `regions` | — | `repeater` role: regions whose scoped floods it forwards, see [Regions](#regions) |
| `unscoped_flood` | `true` | `repeater` role with `regions`: forward floods without a scope |
| `default_scope` | — | region scope of the floods the node starts; the app may change it on a client |
| `owner_info` | — | `repeater` role: owner info shown by the apps (`\|` starts a new line) |
| `rx_boosted_gain` | `true` for `repeater`, else `false` | SX126x RX boosted gain: better sensitivity, about 0.6 mA more while receiving (needs the sx126x `busy_pin`) |
| `loop_detect` | `minimal` | when forwarding: drop floods that already passed this node (`off`, `minimal`, `moderate`, `strict`) |
| `flood_max` | `64` | when forwarding: hops after which floods are no longer forwarded |
| `flood_max_unscoped` | `64` | the same for floods without a scope |
| `flood_max_advert` | `8` | the same for adverts |
| `private_key_export` | `false` | the app may read the node's private key (upstream `ENABLE_PRIVATE_KEY_EXPORT`); needed for MQTT auth tokens, see [MQTT upload](#mqtt-upload-letsmesh) |
| `client_repeat` | `false` | role `client`: also forward other nodes' packets on the `sx126x` frequency (see [Client repeat](#client-repeat)) |
| `telemetry_base` | `all` | who gets this node's telemetry (battery) on request: `all`, `favourites` (contacts marked in the app) or `deny` |
| `telemetry_location` | `deny` | the same for the node's position in telemetry |
| `telemetry_environment` | `all` | the same for `telemetry_sensors` (a repeater sends them to logged-in admins only) |
| `telemetry_sensors` | — | ESPHome sensors in telemetry, see [Sensors in telemetry](#sensors-in-telemetry) |
| `on_message` | — | automation for every received text message, see [Automations](#automations) |

### Channels

```yaml
meshcore:
  channels:
    - name: Public                      # MeshCore public channel, built-in key
    - name: "#test"                     # hashtag channel: key derived from the name
    - name: Family                      # private channel
      key: !secret meshcore_family_key  # 16 or 32 bytes, base64 or hex
```

A hashtag channel's key is derived from its exact name (`#tarnow` and `#tarnów` are different
channels). For a private channel, generate a key with `openssl rand -base64 16` and enter the same
name and key in the app on every device. The channel number used by the app and by Home Assistant
is the position in this list, starting from 0.

Channels from YAML take the first slots and cannot be changed from the app. The remaining slots, up
to `max_channels`, can be added and removed in the app and are kept in NVS (128-bit keys, as the
companion protocol). Changing `max_channels` clears the channels saved from the app; adding YAML
channels takes the first app slots over.

### Clock

Adverts and messages carry UNIX timestamps, and nodes ignore an advert that is not newer than the
last one they saw from the same sender. With a `time:` component (SNTP, Home Assistant, GPS) the node
uses the system clock. Without one it counts from the firmware build time, moved forward when the mesh
or the app supplies a later time, as MeshCore does on boards without an RTC; after a reboot its adverts
may then be ignored until that clock passes the last one peers saw.

## MeshCore app

### Over TCP

```yaml
meshcore:
  tcp_port: 5000
```

In the app, choose a TCP/IP connection with the node's IP address and port 5000. The Home Assistant
MeshCore integration connects the same way.

### Over Bluetooth LE

```yaml
meshcore:
  ble:
    pin: 123456
```

The node advertises as `MeshCore-<name>`; pair it from the app and enter the PIN. It keeps one BLE
connection at a time. The component uses its own NimBLE stack, so it cannot be combined with the
`esp32_ble*` components; Wi-Fi and BLE work together.

### Behaviour

- One app at a time; with both TCP and BLE, replies go to the app that sent the last command.
- Messages received while no app is connected are kept (up to 32, oldest channel message dropped
  first) and delivered when an app connects.
- The radio, the identity and the node type come from YAML. Channels added in the app are kept (see
  [Channels](#channels)). A position set in the app is kept in NVS and used instead of `latitude` /
  `longitude` (clearing it to 0, 0 goes back to them), and so is the app's choice whether adverts
  carry the position; it goes out with the next advert. Name and contact settings changed in the app
  apply until the next reboot. A client takes radio settings from the app (see
  [Client repeat](#client-repeat)); a repeater refuses radio changes that do not match the `sx126x`
  settings. TX power changes are refused unless they match `pa_power`.
- Contact adding follows the app's setting: with manual adding (the Home Assistant integration sets
  it), heard nodes are only reported as discovered and stay out of the contacts until added from
  the app. A contact's route (`out_path`) is learned when it answers (a message, a request, a path
  discovery); until then messages to it are flooded.
- App CLI commands: `ver`, `board`, `get name`, `get radio`, `get tx`, `get bat`, `uptime`,
  `get wifi.status|ssid|ip|rssi|enabled`, `set wifi.enabled 0|1`, `reboot`.

### Wi-Fi from the app

With `wifi:`, `set wifi.enabled 0` turns Wi-Fi off and `set wifi.enabled 1` turns it on again,
immediately and across reboots. For a portable node: Wi-Fi off saves power and lets the ESP32 read
ADC2 pins (they cannot be read while Wi-Fi runs); Wi-Fi on for OTA updates. An app without a CLI
console can send the command from a computer over BLE or TCP with the
[meshcore Python package](https://github.com/fdlamotte/meshcore_py).

### Battery

```yaml
sensor:
  - platform: adc
    id: battery
    pin: GPIO34
    attenuation: 12db
    filters:
      - multiply: 2.0          # divider 1:2

meshcore:
  battery_voltage: battery
```

The last valid reading is reported to the app (battery and stats), in repeater status and in
telemetry. Other nodes (and the Home Assistant integration's "tracked clients") request this node's
telemetry over the air; `telemetry_base` and `telemetry_location` decide who gets an answer. Telemetry
settings changed in the app are kept in NVS and used instead of these options. The Home Assistant
integration shows a node on its map (`device_tracker`) only from the position in its telemetry, not
from adverts: set `telemetry_location: all` (or `favourites`) and a position on that node. Nodes without a battery set `external_power: true`; MeshCore has no "mains powered" flag,
and a 🔌 in the node name is the usual hint for other users.

### Sensors in telemetry

Any ESPHome sensor can go into the node's telemetry, as upstream's environment sensors do (BME280,
INA219, ...). Telemetry is Cayenne LPP: channel 1 is the node itself (battery, position), sensors take
channels from 2 in list order. Give values of one device the same channel:

```yaml
meshcore:
  telemetry_sensors:
    - sensor: bme_temperature        # channel 2
      type: temperature
    - sensor: bme_humidity
      type: humidity
      channel: 2
    - sensor: bme_pressure
      type: pressure
      channel: 2
    - sensor: poe_voltage            # channel 3
      type: voltage
```

The value goes out in the type's unit: `temperature` °C (0.1), `humidity` % (0.5), `pressure` hPa
(0.1), `voltage` V (0.01), `current` A (0.001), `power` W, `energy` kWh (0.001), `illuminance` lx,
`concentration` ppm, `distance` m (0.001), `altitude` m, `load` kg (0.001), `frequency` Hz,
`percentage` %, `direction` °, `analog_input` (0.01), `generic`, `digital_input` / `presence` /
`switch` (0 / 1). Convert other units with ESPHome filters; values outside a type's range are clipped.

A client answers with the sensors when `telemetry_environment` (or the app's setting) allows it; a
repeater sends them to logged-in admins, guests get the battery only, as `simple_repeater`. The apps
and the Home Assistant integration show the values per channel.

## Client repeat

A client can forward other nodes' packets as well, like the stock companion firmware:

- From the app (radio settings, "repeat"): as upstream, client repeat is allowed only on the off-grid
  frequencies 433.000, 869.495 and 918.000 MHz, so the app switches the radio to one of them. The app's
  radio settings and repeat flag are kept in NVS over the `sx126x` YAML ones; setting the YAML radio
  again without repeat goes back to YAML. While on an off-grid frequency the node does not hear the
  main mesh.
- `client_repeat: true` in YAML: forwarding on the `sx126x` frequency itself, e.g. the main mesh. The
  node still advertises as a client, not as a repeater. The app can turn it off (kept in NVS).

## Repeater

```yaml
meshcore:
  role: repeater
  admin_password: !secret meshcore_admin_password
  guest_password: ""          # open guest access; omit for admins only
```

The node forwards flood and direct traffic and advertises as a repeater. Other nodes log in with one
of the passwords, as with MeshCore's `simple_repeater`:

- guests, read-only logins and admins: status (uptime, battery, queue, packet counts, airtime, last
  SNR/RSSI), telemetry (battery voltage; read-only and admins also the `telemetry_sensors`), neighbours
  (repeaters heard directly, zero hop), owner info;
- admins: the access list and a remote CLI: `ver`, `clock`, `time <epoch>`, `advert`, `reboot`,
  `neighbors`, `discover.neighbors`, `region`, `region get <name>`, `region default`,
  `get name|radio|freq|tx|af|dutycycle|repeat|lat|lon|advert.interval|flood.advert.interval|advert.loc|role|`
  `owner.info|path.hash.mode|loop.detect|flood.max|flood.max.unscoped|flood.max.advert|multi.acks|`
  `guest.password|ro.password|allow.read.only|rxdelay|txdelay|direct.txdelay|cad|radio.rxgain|int.thresh|`
  `agc.reset.interval|adc.multiplier|extra.sf` (the apps' repeater settings).
  Settings (`set ...`, `region put|allowf|denyf|...`) stay in YAML.
- anyone, without a login: the regions it forwards, its name and owner info, and its clock (the apps'
  repeater info), at most 4 answers per 3 minutes.
- node discovery: the repeater answers discover requests for repeaters (at most 4 per 2 minutes), and
  `discover.neighbors` (the apps' "discover neighbours") asks nearby repeaters to answer; those that do
  join the neighbour list.

Up to 16 logged-in clients are kept in RAM; after a reboot clients log in again, and the neighbour
list starts empty. Without either password the node forwards traffic but ignores logins.

### Regions

```yaml
meshcore:
  role: repeater
  regions:
    - pl-krk                  # floods scoped to #pl-krk are forwarded
    - name: pl-waw
      flood: false            # known, but its floods are not forwarded
  unscoped_flood: true        # floods without a scope (region "*"); false forwards only the regions above
  default_scope: pl-krk       # scope of the repeater's own floods (adverts, replies to unscoped requests)
  owner_info: "Jan|jan@example.com"
```

As upstream regions: a scoped flood packet carries a code made with the region's key (from its name,
`#pl-krk`), and a repeater with `regions` forwards it only if the region is listed with `flood: true`.
Replies go back in the scope of the request. Without `regions` the repeater forwards every flood, scoped
or not, and tells the apps it forwards `*`. Write region names in lower case, as the apps do: the key depends on the case, so `KRK` is another
region than the apps' `krk`. Private regions (`$name`) and region hierarchies are not
supported.

A client sends its floods in the scope the app chooses (the default scope is kept in NVS; `default_scope`
sets the initial one), as the companion firmware.

A repeater is also a chat node for its own app (TCP/BLE). Apps show direct messages from a repeater
contact in its status screen rather than in a chat, so to reach phones from a repeater use a channel.

## Sensors

Radio and mesh statistics, the values of the repeater status (the apps show them too), published every
`update_interval`; counters (`total_increasing`) start at 0 on boot. They need the sx126x `busy_pin`.

```yaml
sensor:
  - platform: meshcore
    update_interval: 60s       # default 60s
    noise_floor:
      name: "Noise floor"
    recv_errors:
      name: "Receive errors"
```

| Sensor | Unit | |
|---|---|---|
| `noise_floor` | dBm | noise while no packet comes in, as upstream: every 2 s the average of 64 readings (floor at most -120) |
| `last_rssi`, `last_snr` | dBm, dB | of the last packet received |
| `packets_received`, `packets_sent` | | packets |
| `recv_errors` | | packets lost to a bad header or CRC (a header seen, no packet followed) |
| `flood_dups`, `direct_dups` | | packets heard again (the copies other repeaters send) |
| `tx_airtime`, `rx_airtime` | s | time on air sending / receiving |
| `tx_queue` | | packets waiting to be sent |

A noise floor well above about -120 dBm (62.5 kHz) is noise reaching the radio. With a 50 Ω load in place
of the antenna it tells the two apart: if the floor drops, the noise comes from the air (a band-pass
cavity filter helps against nearby LTE / GSM), if not, from the node's own electronics. Many receive
errors with good signal levels are another sign of interference.

## Automations

### on_message

Variables: `sender` (contact name, or the sender name in a channel message), `channel` (channel name,
empty for a direct message) and `text`.

```yaml
meshcore:
  on_message:
    - if:
        condition:
          lambda: return channel.empty();
        then:
          - meshcore.send_message:
              to: !lambda return sender;
              text: !lambda 'return "echo: " + text;'
```

### Actions

```yaml
- meshcore.send_message:
    channel: Public          # by channel name; omitted = the first channel
    text: "Hello mesh"

- meshcore.send_message:
    to: "Alice"              # contact name prefix, or hex public key prefix
    text: "Hi"

- meshcore.send_advert:
    flood: true              # false = zero hop (direct neighbours only)
```

### Home Assistant

With `tcp_port`, the [MeshCore integration](https://github.com/meshcore-dev/meshcore-ha) connects to
the node: it fires `meshcore_message` for every received message and offers `meshcore.send_message`
and `meshcore.send_channel_message`. For commands, accept direct messages only and check
`pubkey_prefix`: direct messages are authenticated by the sender's key, while the sender name in a
channel message is plain text.

```yaml
automation:
  - alias: "MeshCore: status on request"
    triggers:
      - trigger: event
        event_type: meshcore_message
        event_data:
          message_type: direct
          pubkey_prefix: a1b2c3d4e5f6      # the phone's node
    conditions: "{{ trigger.event.data.message | lower | trim == 'status' }}"
    actions:
      - action: meshcore.send_channel_message
        data:
          channel_idx: 2                   # private channel "Family"
          message: "Home: {{ states('sensor.outdoor_temperature') }} °C"
```

### MQTT upload (LetsMesh)

The integration can publish the packets the node hears to MQTT brokers such as LetsMesh (its "Manage
MQTT Brokers" options). LetsMesh logs in with a token signed by the node's private key, which the
integration reads from the node: set `private_key_export: true`. The TCP port has no login, so anyone
who can reach it can then read the key and act as this node; keep the port on a trusted network.

## Limitations

- No channel activity detection (CAD) before transmitting. As upstream's SX126x driver, a send is held
  while a packet is coming in (preamble or header seen).
- Regions: public ones only (no `$private` keys), no hierarchy, set in YAML (no `region` CLI changes);
  no telemetry subscriptions (they are refused).
- No room server role, no private key import from the app (export only with `private_key_export`).

## Updating MeshCore

```sh
tools/update-upstream.sh companion-v1.19.0   # any MeshCore tag or branch
```

The script replaces `libs/MeshCore/src` and `libs/MeshCore/ed25519` with that version's files and
records it in `libs/MeshCore/UPSTREAM`.

## License

MIT. MeshCore is MIT licensed (`libs/MeshCore/LICENSE-MeshCore.txt`); the bundled orlp/ed25519 is zlib
licensed (`libs/MeshCore/ed25519/license.txt`).
