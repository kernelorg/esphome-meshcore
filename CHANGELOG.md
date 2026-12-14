# Changelog

## Unreleased

- Sensor platform: besides `noise_floor`, the values of the repeater status: `last_rssi`, `last_snr`,
  `packets_received`, `packets_sent`, `recv_errors`, `flood_dups`, `direct_dups`, `tx_airtime`,
  `rx_airtime`, `tx_queue`.
- Receive errors (packets lost to a bad header or CRC) and duplicate packets are counted; the repeater
  status and the app's statistics showed 0 for them.

## v7.3 — 2026-12-14

- Noise floor: the radio's noise floor is measured as upstream (it was always 0 in the repeater status
  and the app's statistics), and the new `meshcore` sensor platform publishes it (`noise_floor`), e.g.
  for Home Assistant or statsd.

## v7.2 — 2026-12-14

- `rx_boosted_gain`: the SX126x RX boosted gain mode, on by default for a repeater and off for a client
  (as upstream). It is kept through the chip's sleep, logged at boot ("RX gain: boosted (0x96)"), and
  `get radio.rxgain` reports it. Before, the chip always received in its power-saving mode.

## v7.1 — 2026-12-14

- Repeater: the apps' repeater settings page can read all its values; the remote CLI answers
  `get dutycycle`, `loop.detect`, `flood.max`, `flood.max.unscoped`, `flood.max.advert`, `multi.acks`,
  `guest.password`, `ro.password`, `allow.read.only`, `rxdelay`, `txdelay`, `direct.txdelay`, `cad`,
  `radio.rxgain`, `int.thresh`, `agc.reset.interval`, `adc.multiplier` and `extra.sf` instead of "Unknown command".
- Forwarding, as upstream `simple_repeater`: loop detection (`loop_detect`, default `minimal`) and hop
  limits (`flood_max`, `flood_max_unscoped`, `flood_max_advert`; defaults 64, 64, 8). Before, adverts were
  forwarded however far they had come.
- `get flood.advert.interval` answers in hours, as upstream (it gave minutes); `get advert.interval`
  (zero-hop adverts, minutes) is 0.

## v7 — 2026-12-03

- MeshCore stack from upstream `companion-v1.19.0` (was `companion-v1.18.0`): empty contact slots are
  skipped, direct text must be valid UTF-8, a flood ACK for this node again retries the return path; the
  apps see firmware `v1.19.0-esphome`.
- Repeater, as `simple_repeater` 1.19.0:
  - `readonly_password`: read-only logins, which get the sensors in telemetry like admins.
  - Guest and read-only logins never push admins out of the access list, nor turn an admin's entry
    into a guest one.
  - Requests have their own replay counter, so a CLI command no longer makes the next request look
    replayed.
  - Admin CLI text that is not valid UTF-8, or is the repeater's own reply coming back, is dropped.
  - Telemetry subscriptions are answered as upstream without regions (refused), instead of timing out.
  - CLI `get advert.loc`.
- `path_hash_size`: 1, 2 or 3 bytes per repeater hash in the paths of the node's own flood packets, as
  upstream `path.hash.mode`; the app's setting (radio settings) is applied and kept in NVS, before it was
  refused. Repeater CLI `get path.hash.mode`.
- Regions, as upstream: a repeater with `regions` forwards only the scoped floods of the regions it
  allows (and unscoped floods unless `unscoped_flood: false`), and replies in the request's scope; its
  own floods use `default_scope`. Repeater CLI `region`, `region get`, `region default`.
- A repeater answers anonymous queries from the apps: its regions (`*` without `regions`), name and
  `owner_info`, and clock; before the apps' repeater info timed out. `owner_info` is also in the owner
  info request and CLI `get owner.info`.
- A client sends its floods in the scope the app sets (scope override, or the default scope, kept in
  NVS); before the app's region settings were accepted but not applied.
- Companion CLI: `get ble.name`; `set ble.name` and `adc.multiplier` answer as on boards without them.
- Build warning for region names with capital letters (the apps use lower case; the key depends on it).
- RX/TX log lines show whether a flood is scoped and the path hash size.

## v6.1 — 2026-11-30

- Fix: with radio settings saved from the app (e.g. client repeat), the radio failed at boot
  ("Unsupported chip version"): they were applied before `sx126x` had set up SPI.

## v6 — 2026-11-30

- `telemetry_sensors`: ESPHome sensors in the node's telemetry (Cayenne LPP channels from 2, as
  upstream's environment sensors), with `telemetry_environment` for who gets them; a repeater sends
  them to logged-in admins.

## v5 — 2026-11-29

- Repeater: node discovery as `simple_repeater`. It answers discover requests, and the admin CLI
  `discover.neighbors` (the apps' "discover neighbours") fills the neighbour list from the answers;
  before, the apps reported old firmware.
- Sends no longer block the ESPHome loop for the packet's airtime (about 1 s, "took a long time"
  warnings): the node starts the transmission and polls the chip for its end. It uses the `sx126x`
  BUSY pin, read from the `sx126x` config.
- A send waits while a packet is coming in (preamble or header seen), as upstream's SX126x driver;
  before, the node could transmit over an incoming packet and lose it. A packet received just before a
  send is read first.
- Build date reported to the apps in upstream's format ("29 Nov 2026"); `ver` answers as upstream.

## v4 — 2026-11-29

- Client repeat: a client forwards other nodes' packets when the app turns repeat on with the radio
  on an off-grid frequency (433.000 / 869.495 / 918.000 MHz, as upstream), or with `client_repeat: true`
  on the YAML frequency.
- `private_key_export`: the app may read the private key (as upstream `ENABLE_PRIVATE_KEY_EXPORT`), for
  the Home Assistant integration's MQTT auth tokens (LetsMesh).
- A client takes radio settings (frequency, bandwidth, SF, CR) from the app, kept in NVS; before they
  were refused unless they matched YAML. Repeaters still refuse them.

## v3 — 2026-11-29

- A position set in the app is kept in NVS and preferred over the YAML one; (0, 0) goes back to YAML.
- The app's "position in adverts" setting is applied (it was accepted but ignored) and kept in NVS.
- Telemetry permissions set in the app are kept in NVS and used instead of `telemetry_base` /
  `telemetry_location` (before, a reboot went back to the YAML ones).

## v2 — 2026-11-29

- `max_channels`: channel slots, default 40 (was 8), up to 255.
- Channels added or removed in the app are kept in NVS; YAML channels stay fixed in the first slots.
- Telemetry requests from contacts are answered (battery, optionally position), as the companion does;
  `telemetry_base` / `telemetry_location` set who gets them. Before, requests timed out (e.g. a
  "tracked client" in the Home Assistant integration).
- Log tells discovered-only nodes (manual contact adding) from new contacts.

## v1 — 2026-11-29

First release. MeshCore stack from upstream `companion-v1.18.0`, unmodified.

### Node
- MeshCore node on the ESPHome `sx126x` radio, esp-idf framework; works on Ethernet-only boards.
- Arduino/Crypto calls of MeshCore implemented on ESP-IDF (`esp_timer`, FreeRTOS, mbedTLS) in
  `libs/MeshCore/compat`; `tools/update-upstream.sh` updates MeshCore to another tag.
- Identity generated on first boot and kept in NVS, or set with `private_key`.
- Adverts (chat or repeater type, optional position) after boot and every `advert_interval`.
- Clock: system time when a `time:` component has set it, otherwise build time + uptime, moved forward
  by the mesh or the app.
- Contacts from adverts, up to `max_contacts` (default 100, max 500), in PSRAM when present, saved in
  NVS (new contacts after 15 s, refreshed adverts after 5 min).
- Direct messages with ACK; group channels: `Public`, `#hashtag`, private keys.
- Build warning when the `sx126x` sync word is not MeshCore's.

### Repeater
- `role: repeater` forwards flood and direct traffic.
- `admin_password` / `guest_password`: logins over the air as `simple_repeater`, with status,
  telemetry, neighbours, owner info, access list (admin) and a remote admin CLI.

### MeshCore app
- Companion protocol v14 (as upstream `companion_radio`) over TCP (`tcp_port`) and Bluetooth LE
  (`ble`: Nordic UART service, static PIN with bonding, NimBLE).
- Contacts with since-sync, messages with offline queue and delivery confirmations, channels, adverts,
  login / status / telemetry / binary requests, trace, path discovery, signing, stats.
- CLI status commands (version, Wi-Fi, IP, radio, battery) and `set wifi.enabled 0|1` to switch
  Wi-Fi, kept across reboots; the apps' `NN|` command prefix.

### ESPHome
- `on_message` trigger; `meshcore.send_message` and `meshcore.send_advert` actions.
- `battery_voltage`: a voltage sensor reported to the apps (last valid reading kept).
- `external_power`: nodes without a battery report a full cell instead of 0 mV.

### Examples
- `examples/repeater-esp32-poe2.yaml`: rooftop repeater, Ethernet/PoE, Home Assistant entities.
- `examples/client-esp32-ble.yaml`: portable client for the phone app over Bluetooth, battery sensor.
