<p align="center">
  <img src="Logo_Goose.png" width="160" alt="Goose logo"/>
</p>

<h1 align="center">rusty_farm_ctrl_2000</h1>

<p align="center">
  Async Rust firmware for the ESP32-C3 Super Mini — MQTT-controlled digital I/O with ADS1115 analog sampling.
</p>

---

## Overview

`rusty_farm_ctrl_2000` is a no-std Embassy async firmware for the **ESP32-C3 Super Mini** that bridges MQTT messages to physical I/O:

- **4 digital outputs** (GPIO 1–4) controlled by JSON MQTT commands
- **4 analog inputs** via an ADS1115 16-bit ADC over I2C, published every second
- **WiFi + MQTT** credentials stored in a dedicated flash partition — no recompile to reprovision
- **Onboard LED** (GPIO8) blinks on every TX/RX: single blink = analog publish, double blink = GPIO command received

## Hardware

| Signal | Pin |
|---|---|
| GPIO output 1 | GPIO1 |
| GPIO output 2 | GPIO2 |
| GPIO output 3 | GPIO3 |
| GPIO output 4 | GPIO4 |
| ADS1115 SDA | GPIO21 |
| ADS1115 SCL | GPIO20 |
| Onboard LED | GPIO8 (active-LOW) |

## MQTT Topics

| Direction | Topic | Payload |
|---|---|---|
| Subscribe | `{device_id}/gpio/cmd` | `{"pin":1,"state":true}` |
| Publish | `{device_id}/analog` | `{"ch0":1234,"ch1":5678,"ch2":9012,"ch3":3456}` |
| Publish | `{device_id}/gpio/state` | `{"pin":1,"state":true}` *(on actual state change only)* |

`gpio/state` is only published when a command causes a real level change — commanding a pin to its current state produces no message.

## Toolchain

Requires nightly Rust and the RISC-V target (already configured via `rust-toolchain.toml`):

```bash
rustup toolchain install nightly
rustup target add riscv32imc-unknown-none-elf
cargo install espflash
```

## Provisioning

Edit credentials in `tools/provision.py` then flash:

```bash
python3 tools/provision.py --flash
```

Config is stored in a dedicated 4 KB flash partition at `0x310000`. Fields:

```python
CONFIG = {
    "wifi_ssid":  "YourSSID",
    "wifi_pass":  "YourPassword",
    "mqtt_host":  "192.168.1.100",
    "mqtt_port":  1883,
    "mqtt_user":  "",
    "mqtt_pass":  "",
    "device_id":  "farm-ctrl-001",
}
```

## Build & Flash

```bash
cargo run --release
```

`espflash` flashes and opens the serial monitor automatically. To monitor an already-flashed device:

```bash
espflash monitor
```

## Example Commands

Set GPIO1 high:
```bash
mosquitto_pub -h 192.168.1.100 -t farm-ctrl-001/gpio/cmd -m '{"pin":1,"state":true}'
```

Set GPIO1 low:
```bash
mosquitto_pub -h 192.168.1.100 -t farm-ctrl-001/gpio/cmd -m '{"pin":1,"state":false}'
```

Subscribe to analog readings:
```bash
mosquitto_sub -h 192.168.1.100 -t farm-ctrl-001/analog
```

## Stack

| Crate | Role |
|---|---|
| `esp-hal 1.1` | Hardware abstraction (GPIO, I2C, RNG) |
| `esp-rtos 0.3` | Embassy async scheduler + time driver |
| `esp-radio 0.18` | WiFi driver |
| `embassy-net 0.9` | TCP/IP + DNS |
| `esp-storage 0.9` | Flash config partition |
| `mqtt_mini` | Minimal MQTT 3.1.1 (built-in, no external dep) |

## License

MIT
