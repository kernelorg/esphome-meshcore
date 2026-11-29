# esphome-meshcore

ESPHome external component that runs a [MeshCore](https://github.com/meshcore-dev/MeshCore) node on an
ESP32 with an SX126x radio, using ESPHome's own `sx126x` component and the **esp-idf** framework
(Ethernet, MQTT, Home Assistant API and the rest of ESPHome work as usual).

The MeshCore stack is upstream code: `libs/MeshCore/src` holds the MeshCore core and chat helpers
unmodified (version in `libs/MeshCore/UPSTREAM`), and `libs/MeshCore/compat` implements the
Arduino and Crypto calls they make on ESP-IDF (`esp_timer`, FreeRTOS, mbedTLS).

## Features

- Adverts with name, type (chat client or repeater) and optional position; periodic flood adverts.
- Contacts learned from adverts, kept across reboots (NVS).
- Direct messages to and from contacts, with ACKs and path learning.
- Group channels: `Public`, `#hashtag` channels and private channels with your own key.
- `repeater` role: forwards flood and direct traffic like a MeshCore repeater; with `admin_password` /
  `guest_password`, other nodes can log in for status, telemetry and neighbours, and admins get a remote CLI.
- `on_message` trigger and `meshcore.send_message` / `meshcore.send_advert` actions.
- MeshCore app connection (companion protocol) over TCP: contacts, direct and channel messages,
  repeater and room-server login, status, telemetry, trace and path discovery.

## Radio settings

MeshCore nodes only hear each other with the same LoRa settings. The EU/UK narrow preset:

```yaml
sx126x:
  id: lora_radio
  hw_version: sx1262
  modulation: LORA
  frequency: 869618000
  bandwidth: 62_5kHz
  spreading_factor: 8
  coding_rate: CR_4_5
  preamble_size: 16
  sync_value: [0x14, 0x24]   # MeshCore's private sync word 0x12
  crc_enable: true
  rx_start: true
  # plus the pins, TCXO and RF switch of your board
```

A radio runs either MeshCore or Meshtastic: the two use different frequencies, bandwidths and sync words.

## Configuration

```yaml
external_components:
  - source: github://kernelorg/esphome-meshcore@main
    components: [meshcore]

time:
  - platform: sntp            # recommended: adverts and messages carry UNIX timestamps

meshcore:
  id: mc
  radio: lora_radio
  name: "My Node"
  channels:
    - name: Public
```

| Option | Default | Description |
|---|---|---|
| `radio` | required | id of the `sx126x` component |
| `name` | required | node name in adverts and as the sender of channel messages (max 31 bytes) |
| `role` | `client` | `client` or `repeater` (forwards other nodes' packets, advertises as a repeater) |
| `latitude`, `longitude` | — | position included in adverts |
| `private_key` | generated | hex Ed25519 private key, 64 bytes (or 96: private + public). Without it a key is generated on first boot and kept in NVS |
| `advert_interval` | `12h` | how often a flood advert is sent; `never` to send only the one after boot |
| `airtime_factor` | `1.0` | MeshCore's TX airtime budget factor |
| `max_contacts` | `100` | size of the contact table (4–500); ~185 bytes of RAM each (PSRAM when present) and 147 bytes of NVS. Changing it clears the saved contacts |
| `channels` | `Public` | up to 8 channels, see below |
| `admin_password` | — | `repeater` role: password for admin logins over the air (status, telemetry, neighbours, access list, remote CLI) |
| `guest_password` | — | `repeater` role: password for guest logins (status, telemetry, neighbours); `""` lets anyone log in as guest |
| `tcp_port` | — | TCP port for the MeshCore app (companion protocol, usually `5000`); needs `wifi:` or `ethernet:` |
| `battery_voltage` | — | id of a `sensor` with the battery voltage in V; reported to the app (battery, stats, own telemetry) |
| `external_power` | `false` | node without a battery (mains, PoE): report a full cell (4.2 V, 100%) instead of 0 mV, which apps show as an empty battery. MeshCore has no "mains powered" flag; a 🔌 in the name is the usual hint |
| `ble` | — | MeshCore app over Bluetooth LE: `pin` (default `123456`), `name` (default `MeshCore-<name>`) |
| `on_message` | — | automation run for every received text message |

### MeshCore app over TCP

```yaml
meshcore:
  tcp_port: 5000
```

In the MeshCore app choose a TCP/IP connection and enter the node's IP address and port 5000.
One app at a time: a new connection replaces the current one. The app's CLI commands for status
work (`ver`, `board`, `get wifi.status`, `get wifi.ssid`, `get wifi.ip`, `get wifi.rssi`, `get radio`,
`get bat`, `uptime`); `set wifi.*` and similar are refused, as these come from YAML. Messages received while no app is
connected are kept (up to 32) and delivered when it connects.

The radio, the identity and the node's type come from YAML. When the app changes the name,
position, channels or contact settings, they apply until the next reboot; radio and TX power
changes are refused unless they match the `sx126x` settings.

### MeshCore app over Bluetooth

```yaml
meshcore:
  ble:
    pin: 123456
```

The node advertises as `MeshCore-<name>`; pair it from the app with the PIN. It uses its own NimBLE
stack, so it cannot be combined with the `esp32_ble*` components; Wi-Fi and BLE work together.
With both `ble` and `tcp_port`, replies go to the app that sent the last command.

With `wifi:`, the app can switch Wi-Fi with the CLI command `set wifi.enabled 0` / `1`; the choice
is kept across reboots. Useful for a portable node: Wi-Fi off saves power and frees ADC2 pins
(an ESP32 cannot read ADC2 while Wi-Fi runs), Wi-Fi on for OTA.

### Repeater logins

```yaml
meshcore:
  role: repeater
  admin_password: !secret meshcore_admin_password
  guest_password: ""        # open guest access; omit to allow admins only
```

As MeshCore's `simple_repeater`, a node logs in with one of the passwords and then gets:

- guests and admins: status (uptime, battery, queue, packet counts, airtime, last SNR/RSSI),
  telemetry (battery voltage), directly heard repeaters (neighbours), owner info;
- admins: the access list and a remote CLI: `ver`, `clock`, `time <epoch>`, `advert`, `reboot`,
  `neighbors`, `get name|radio|freq|tx|af|repeat|lat|lon|advert.interval|role`. Settings (`set ...`)
  stay in YAML.

Up to 16 logged-in clients are kept in RAM; after a reboot clients log in again.
Without either password the node forwards traffic but ignores logins.

### Channels

```yaml
  channels:
    - name: Public                      # MeshCore public channel (built-in key)
    - name: "#poland"                   # hashtag channel: key derived from the name
    - name: Family
      key: "base64-or-hex 16/32 bytes"  # private channel
```

### on_message

Variables: `sender` (contact name, or the sender name in a channel message), `channel`
(channel name, empty for a direct message) and `text`.

```yaml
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
    channel: Public          # by channel name; omitted = first channel
    text: "Hello mesh"

- meshcore.send_message:
    to: "Alice"              # contact name prefix, or hex public key prefix
    text: "Hi"

- meshcore.send_advert:
    flood: true              # false = zero hop (neighbours only)
```

## Clock

Adverts and messages carry UNIX timestamps, and nodes ignore an advert that is not newer than the
last one they saw from the same sender. With a `time:` component (SNTP, Home Assistant, GPS) the
node uses the system clock. Without one it counts from the firmware build time, moved forward when
the mesh supplies a later time, as MeshCore does on boards without an RTC; after a reboot its adverts
may then be ignored until that clock passes the last one peers saw.

## Example

[`meshcore-example.yaml`](meshcore-example.yaml): Olimex ESP32-POE2 (Ethernet) with a Seeed Wio-SX1262,
a Home Assistant text entity to send to `Public`, a text sensor with the last message and an advert button.

## Updating MeshCore

```sh
tools/update-upstream.sh companion-v1.18.0   # any MeshCore tag or branch
```

The script replaces `libs/MeshCore/src` and `libs/MeshCore/ed25519` with that version's files and
records it in `libs/MeshCore/UPSTREAM`.

## License

MIT. MeshCore is MIT licensed (`libs/MeshCore/LICENSE-MeshCore.txt`); the bundled orlp/ed25519
is zlib licensed (`libs/MeshCore/ed25519/license.txt`).
