# Changelog

## Unreleased

First version.

- MeshCore node on the ESPHome `sx126x` radio, esp-idf framework (works with Ethernet-only boards).
- MeshCore core and `BaseChatMesh` from upstream `companion-v1.18.0`, unmodified; Arduino/Crypto calls
  implemented on ESP-IDF (`esp_timer`, FreeRTOS, mbedTLS) in `libs/MeshCore/compat`.
- Identity generated on first boot and kept in NVS, or set with `private_key`.
- Adverts (chat client or repeater, optional position), after boot and every `advert_interval`.
- Clock: system time when a `time:` component has set it, otherwise build time + uptime, moved forward by the mesh.
- Contacts from adverts, saved in NVS (new ones after 15 s, refreshed adverts lazily after 5 min); up to
  `max_contacts` (default 100, max 500), the table in PSRAM when present; direct messages with ACK; group channels (`Public`, `#hashtag`, own key).
- `repeater` role; `admin_password` / `guest_password`: logins over the air as `simple_repeater`, with
  status, telemetry, neighbours, owner info, access list (admin) and a remote admin CLI.
- `on_message` trigger; `meshcore.send_message` and `meshcore.send_advert` actions.
- `tcp_port`: MeshCore app connection over TCP (companion protocol v14, as upstream `companion_radio`):
  contacts, messages and offline queue, channels, adverts, login/status/telemetry/binary requests,
  trace, path discovery, signing, stats; status CLI commands (Wi-Fi, IP, radio, battery, version).
- `battery_voltage`: a voltage sensor reported to the app (last valid reading kept).
- `external_power`: nodes without a battery report a full cell instead of 0 mV.
- `ble`: MeshCore app over Bluetooth LE (Nordic UART service, static PIN with bonding, NimBLE).
- CLI `set wifi.enabled 0|1` switches Wi-Fi from the app, kept across reboots.
