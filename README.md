# IoT Reflow Oven — ESP32 Discrete PID Controller (ESP-IDF / FreeRTOS)

An **ESP32-based SMD reflow oven retrofit controller** written in **C (ESP-IDF & FreeRTOS)** with deterministic 4 Hz thermocouple acquisition over VSPI, a discrete filtered-derivative PID controller, 13-bit LEDC PWM actuation, an embedded HTTP control API, and Python thermal modeling tools.

> **[Launch the Live Browser PID Oscilloscope](https://ellops.github.io/?lab=reflow#lab)** — Test `dpid.c` Ziegler-Nichols & Cohen-Coon presets, SAC305 / Sn63 profiles, and step disturbances directly in your browser.

---

## System Architecture

```mermaid
flowchart LR
    TC["Thermocouple Probe"] -->|"VSPI @ 2 MHz (16-bit)"| TEMP["temp_task (4 Hz / 250 ms)"]
    TEMP -->|"Normalized Temperature"| PID["pid_task (4 Hz / dpid.c)"]
    PID -->|"13-bit 500 Hz LEDC PWM (GPIO 21)"| SSR["Heating Element"]
    HTTP["ESP HTTP Server (/ & /receiver)"] <-->|"Setpoint, PID Gains, Local/Remote Mode"| PID
    PY["Python Interface & Thermal Model (interface/)"] <-->|"HTTP Telemetry & Tuning"| HTTP
```

---

## Firmware Highlights

- **4 Hz Thermocouple Acquisition (`temp_task` in `main/iot_oven_main.c`):**
  - Reads 16-bit frames over `VSPI_HOST` at `2 MHz` (`MOSI=23`, `MISO=19`, `SCK=18`, `CS=5`).
  - Detects open thermocouple faults (`bit 14`), decodes 0.25 °C resolution (`res >>= 3; temperature = res * 0.25f`), and normalizes plant input for closed-loop control.
- **Discrete Filtered-Derivative PID (`main/dpid.c`):**
  - Difference-equation implementation with derivative filter coefficient `N_filter = 100` (`B0, B1, B2` / `A0, A1, A2` coefficients) and configurable sample time `Ts`.
  - Runtime gain re-tuning (`pid_tune`) supporting Ziegler-Nichols and Cohen-Coon presets.
- **High-Resolution PWM Actuation (`main/hal.c`):**
  - 13-bit `LEDC_TIMER_13_BIT` PWM at `500 Hz` on `GPIO 21` (`LEDC_HIGH_SPEED_MODE`).
- **Network Telemetry & Tuning (`main/comms.c`):**
  - Wi-Fi SoftAP + embedded `esp_http_server` exposing `GET /` (telemetry stream) and `POST /receiver` (live setpoint, `kp/ki/kd` tuning, manual duty override, and local/remote mode switching).
- **Python Modeling & Validation (`interface/` & `tests/`):**
  - Includes thermal modeling (`interface/modelv2.py`), live plotting/control clients (`interface.py`, `graph.py`, `clienthttp.py`), and open-loop/PID step response tests (`tests/`).

---

## Build & Flash (ESP-IDF)

```bash
idf.py set-target esp32
idf.py build
idf.py -p <PORT> flash monitor
```

Default SoftAP settings are defined in `main/definitions.h` (`EXAMPLE_ESP_WIFI_SSID`, `EXAMPLE_ESP_WIFI_PASS`).

---

## License

Released under the [GNU General Public License v3.0](LICENSE).
