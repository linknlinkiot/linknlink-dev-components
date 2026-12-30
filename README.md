# linknlink-dev-components

Reusable ESP-IDF v6.0.x (`ESP32-S3`) component collection maintained by LinknLink for open-source ESPHome / Home Assistant devices such as [emotion-ultra-esphome](https://github.com/linknlinkiot/emotion-ultra-esphome).

## Included Components (28)

| Component | Purpose |
| :--- | :--- |
| [board_input](./board_input) | User/reset button driver (requires board `board_pins`) |
| [board_io](./board_io) | Opt-in gateway board I/O driver: LED, relay, button, ADC, factory UART (`CONFIG_LINKNLINK_BOARD_IO`) |
| [board_ir](./board_ir) | Low-level IR LEDC/RMT & GPIO ISR driver (requires `board_pins`) |
| [board_kv](./board_kv) | NVS key-value storage wrapper |
| [board_led](./board_led) | Status RGB LED controller (requires `board_pins`) |
| [board_network](./board_network) | Wi-Fi / SNTP helper utilities |
| [board_settings](./board_settings) | Persistent device & MQTT settings |
| [emotion_event_bus](./emotion_event_bus) | Sensor & UI event bus |
| [emotion_nvs](./emotion_nvs) | Sensor NVS layout & radar config storage |
| [emotion_opt3004](./emotion_opt3004) | `OPT3004` ambient light sensor driver (`I2C0`) |
| [emotion_radar](./emotion_radar) | 60 GHz radar UART2 + optional SPI point-cloud (`0x0A08`), Range FFT (`0x0E02`), multi-baudrate XMODEM upgrader, raw frame callback, and opt-in doorway people counter (`CONFIG_EMOTION_RADAR_PEOPLE_COUNTER`) |
| [emotion_shtxx](./emotion_shtxx) | Optional SHTxx soft-I2C driver with USB-JTAG pin release |
| [emotion_vsm](./emotion_vsm) | Vital Signs Monitoring (VSM) parser (`0x0A13`/`0x0A14`/`0x0A15`), phase ring buffer, and callback hook on top of `emotion_radar` |
| [esphome_runtime](./esphome_runtime) | Bundled ESPHome `2026.10.0` C++ runtime & custom patch reference |
| [eth_w5500](./eth_w5500) | Opt-in dual W5500 SPI Ethernet / L2 bridge driver (requires `espressif__w5500`) |
| [gw_helper](./gw_helper) | ESPHome entity registration & helper utilities |
| [ha_mqtt](./ha_mqtt) | Home Assistant MQTT Discovery bridge & `/mqtt` web UI |
| [ha_mqtt_transport](./ha_mqtt_transport) | ESP-IDF MQTT client transport wrapper (plain TCP / MQTTS) |
| [ir_app](./ir_app) | ESPHome IR Transmitter/Receiver proxy, dynamic AC protocols, and IR learning |
| [lua_ir](./lua_ir) | PSRAM-backed Lua 5.4.7 VM and AC IR protocol parser/encoder (`origin.lua` / `decode.lua`) |
| [modem_4g](./modem_4g) | Opt-in 4G PPP cellular modem driver (requires `espressif__esp_modem`) |
| [net_manager](./net_manager) | Opt-in multi-uplink manager for Ethernet, Wi-Fi STA, and 4G PPP (`CONFIG_LINKNLINK_NET_MANAGER`) |
| [psram_ringbuf](./psram_ringbuf) | PSRAM-backed lock-free ring buffer |
| [rf_433](./rf_433) | Opt-in 433 MHz RF UART driver (`CONFIG_LINKNLINK_RF_433`) |
| [rs485](./rs485) | Opt-in dual-port RS-485 bus arbiter, Modbus RTU, and DL/T645 driver (`CONFIG_LINKNLINK_RS485`) |
| [sensor_entities](./sensor_entities) | Button gesture, network status, and LED switch entities |
| [system_diagnostics](./system_diagnostics) | System diagnostics helpers |
| [url_ota](./url_ota) | HTTP/HTTPS URL OTA backend |

## Integration & Development

This repository is a pure component library (`EXTRA_COMPONENT_DIRS`) without a standalone `main/` application entry point. Board-specific pin definitions (`board_pins`) and product entity bindings (e.g., `emotion_sensors`) live in the host firmware repository.

To build and test changes locally using [emotion-ultra-esphome](https://github.com/linknlinkiot/emotion-ultra-esphome):

```bash
git clone --recurse-submodules https://github.com/linknlinkiot/emotion-ultra-esphome.git
cd emotion-ultra-esphome
source ~/esp/esp-idf/export.sh   # ESP-IDF v6.0.2
idf.py set-target esp32s3
idf.py build
```

To use a local checkout of `linknlink-dev-components`, edit/commit inside `emotion-ultra-esphome/linknlink-dev-components/` or point `EXTRA_COMPONENT_DIRS` to your local clone.

Pull requests and pushes to `main` are automatically build-verified against `linknlinkiot/emotion-ultra-esphome` via [.github/workflows/build.yml](./.github/workflows/build.yml).

## License

- All component source code in this repository (including [esphome_runtime](./esphome_runtime)) is licensed under the **GNU General Public License v3.0 (GPL-3.0)** — see [LICENSE](./LICENSE).
- **Proprietary Radar Binary Notice**: The prebuilt radar firmware binary image ([emotion_radar/firmware/radar.bin](./emotion_radar/firmware/radar.bin), Andar ADT6101P `v3.18.3`) is copyright of the radar chip vendor and is **not included under the GPL-3.0 open-source license**.
