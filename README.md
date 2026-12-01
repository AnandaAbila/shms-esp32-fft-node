# SHMS ESP32-MPU6500 Edge FFT Vibration Node

Embedded edge-computing sensor node for **Structural Health Monitoring Systems (SHMS)**. Built on an **ESP32** (`esp32doit-devkit-v1`) paired with an **MPU6500** accelerometer, the firmware performs high-speed vibration sampling and on-device Fast Fourier Transform (FFT) processing before streaming compact spectral features over UART.

> **Companion Telemetry & Dashboard Repository:** [AnandaAbila/shms-dual-mqtt](https://github.com/AnandaAbila/shms-dual-mqtt) (Dual-Broker MQTT Failover Gateway & FastAPI Web Dashboard)

## Hardware & DSP Specifications

| Parameter | Specification |
| :--- | :--- |
| **Microcontroller** | ESP32 (`esp32doit-devkit-v1`, ESP-IDF / PlatformIO) |
| **Accelerometer Sensor** | InvenSense MPU6500 (+/- 16g full-scale range) |
| **Sampling Frequency** | 1,000 Hz |
| **FFT Window Size** | 4,096 points (~0.244 Hz frequency resolution) |
| **Output Interface** | UART Serial (115200 baud, CSV telemetry payload; XBee wireless compatible) |

## Experimental Validation Logs (`logs/`)

1. `01_uji_diam_raw.log` - Static baseline noise floor measurement.
2. `02_kantilever_L1_220mm.log` - Cantilever beam natural frequency response (L1 = 220 mm).
3. `03_kantilever_L2_140mm.log` - Cantilever beam natural frequency response (L2 = 140 mm).
4. `04_kantilever_L3_110mm.log` - Cantilever beam natural frequency response (L3 = 110 mm).
5. `05_uji_ketuk_dudukan.log` - Mount tap / impulse excitation response test.

## Build, Flash & Serial Verification

```bash
# Build and upload firmware via PlatformIO
pio run --target upload

# Verify live UART spectral output from the sensor node
python3 uji.py
```
