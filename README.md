# SHMS ESP32-MPU6500 Edge FFT Vibration Node

![Platform](https://img.shields.io/badge/Platform-ESP32--WROOM--32-blue)
![Framework](https://img.shields.io/badge/ESP--IDF-v6.1.0-green)
![Build](https://img.shields.io/badge/Build-PlatformIO-orange)
![Competition](https://img.shields.io/badge/IBDC%202027-TIM%2030-red)

Embedded edge-computing vibration sensor node for **Structural Health Monitoring Systems (SHMS)**, developed by **TIM 30** for the **Innovative Bridge Design Competition (IBDC) 2027 (ICEE ITB 2027)** scaled steel arch bridge model (**Jembatan Bharata Kavaca** — *Through Tied Arch*, 2,500 mm span).

Built on an **ESP32-WROOM-32** (`esp32doit-devkit-v1`, ESP-IDF v6.1.0) paired with an **InvenSense MPU6500** 3-axis accelerometer, the firmware executes deterministic 1,000 Hz FreeRTOS data acquisition, event-driven pre/post-trigger circular buffering, and on-device 4,096-point Radix-2 FFT with three-point parabolic peak interpolation—compressing **24,576 bytes** of raw 3-axis waveform data into a **235-byte** CSV spectral summary (**104.6:1** data reduction).

> **Companion IoT Telemetry & Dashboard Repository:** [AnandaAbila/shms-dual-mqtt](https://github.com/AnandaAbila/shms-dual-mqtt) (Dual-Broker Hot-Standby MQTT Failover Gateway & FastAPI Web Dashboard)

---

## Target Structural Modes (SAP2000 Model Reference)

Modal analysis of the 2,500 mm *Through Tied Arch* steel bridge model in **SAP2000** establishes two primary target natural frequencies for structural health monitoring and stiffness degradation tracking:

| Mode | Structural Behavior | Global Axis | Target Natural Frequency ($f_n$) | Modal Mass Participation |
| :--- | :--- | :--- | :--- | :--- |
| **Mode 1** | Fundamental Lateral Sway ($f_{lat}$) | Y (Transverse) | **6.155 Hz** | 92.8% (UY) |
| **Mode 10** | Primary Vertical Bending ($f_{vert}$) | Z (Vertical) | **98.693 Hz** | 84.9% (UZ) |

---

## System Architecture & Edge DSP Pipeline

```text
+-------------------+     I2C 400 kHz      +-------------------------------------------------------------+
|  MPU6500 / GY6500 | ===================> |                   ESP32-WROOM-32 (240 MHz)                  |
|  - Range: ±16g    |   1,000 Hz Polling   |                                                             |
|  - DLPF: 184 Hz   |  (FreeRTOS 1ms Tick) |  1. Adaptive EMA Baseline & 0.10g Impulse Trigger           |
+-------------------+                      |  2. 72 KiB Static Ring Buffer (201 pre + 3,895 post = 4096) |
                                           |  3. DC Offset Removal + 20% One-Sided Cosine Taper          |
                                           |  4. 4,096-pt Radix-2 FFT (135 ms execution time)            |
                                           |  5. Band Search (3.0–300.0 Hz) + 3-pt Parabolic Interp.     |
                                           +------------------------------+------------------------------+
                                                                          |
                                                    USB-C UART Serial (115,200 bps, 235 B CSV)
                                                    [Expandable: Wi-Fi 802.11 b/g/n / BLE 4.2]
                                                                          v
                                           +-------------------------------------------------------------+
                                           |      Host PC (uji.py) / Dual-Broker MQTT IoT Gateway        |
                                           +-------------------------------------------------------------+
```

---

## Hardware & Edge DSP Specifications

| Parameter | Specification |
| :--- | :--- |
| **Microcontroller** | ESP32-WROOM-32 (`esp32doit-devkit-v1`, Dual-Core Xtensa LX6 @ 240 MHz + FPU, 520 KB SRAM) |
| **Framework / Toolchain** | ESP-IDF v6.1.0 (`framework-espidf @ 4.60100.0`) via PlatformIO |
| **Accelerometer Sensor** | InvenSense MPU6500 / GY-6500 (16-bit ADC, $\pm 16g$ FSR, `2,048 LSB/g`, `0.488 mg/LSB`) |
| **Hardware Anti-Aliasing** | Internal Digital Low-Pass Filter `A_DLPF_CFG = 1` ($f_c = 184\text{ Hz}$), `SMPLRT_DIV = 0` |
| **Sampling Frequency ($f_s$)** | 1,000 Hz nominal ($\Delta t = 1\text{ ms}$ via `vTaskDelayUntil`, dynamically calibrated per event via `esp_timer_get_time()`) |
| **Capture Window ($N$)** | 4,096 samples (`4.096 s`: `201` pre-trigger + `3,895` post-trigger samples; `2.0 s` post-event holdoff) |
| **Trigger & Baseline** | Event-driven `0.10 g` threshold against adaptive EMA baseline ($\alpha_{warm}=0.05$, $\alpha_{run}=0.002$) |
| **Spectral Pipeline** | DC removal $\rightarrow$ 20% one-sided cosine taper $\rightarrow$ 4,096-pt Radix-2 FFT (`135 ms`) $\rightarrow$ 3-pt parabolic interpolation |
| **Frequency Resolution** | $\Delta f \approx 0.244\text{ Hz}$ bin spacing; peak search band `3.0 – 300.0 Hz` (top 3 peaks per axis) |
| **Static DSP Memory** | 72 KiB (`73,728 B` statically allocated in `.bss` for 3-axis ring buffer, FFT arrays & twiddle LUTs) |
| **Data Compression** | `24,576 B` raw 3-axis buffer $\rightarrow$ `235 B` 9-row CSV summary (**104.6:1** reduction) |
| **Output Interface** | USB-C UART Serial (`115200 bps`, CSV payload); expandable to Wi-Fi 802.11 b/g/n & BLE 4.2 IoT Gateway |

---

## Hardware Wiring (I2C 400 kHz)

| ESP32 Pin | GY-6500 / MPU6500 Pin | Function & Configuration |
| :--- | :--- | :--- |
| `3V3` | `VCC` | +3.3 V regulated power supply |
| `GND` | `GND` | Common ground reference |
| `GPIO 22` | `SDA` | I2C Serial Data (400 kHz Fast Mode) |
| `GPIO 21` | `SCL` | I2C Serial Clock |
| `GND` | `AD0` | Locks I2C slave address to `0x68` |
| `3V3` | `NCS` | Selects I2C interface mode (disables SPI) |
| *Unconnected* | `INT` | Deterministic polling driven by 1 kHz FreeRTOS task |

---

## Repository Structure

```text
.
├── src/                        # ESP-IDF C firmware source (I2C driver, FreeRTOS task, ring buffer, Radix-2 FFT)
├── logs/                       # Bench validation serial logs (static noise floor, cantilever beams, mount tap)
│   ├── 01_uji_diam_raw.log
│   ├── 02_kantilever_L1_220mm.log
│   ├── 03_kantilever_L2_140mm.log
│   ├── 04_kantilever_L3_110mm.log
│   └── 05_uji_ketuk_dudukan.log
├── platformio.ini              # PlatformIO environment configuration (esp32doit-devkit-v1, ESP-IDF)
├── sdkconfig.defaults          # Default ESP-IDF kernel, FreeRTOS tick (1000 Hz), and compiler optimizations
├── uji.py                      # Host Python script for live UART parsing and double-precision FFT cross-check
└── README.md
```

---

## Telemetry Output Format (`115200 bps`)

Upon each impulse trigger event (`> 0.10 g`), the firmware logs timing and I2C health diagnostics under the `SENSOR_JEMBATAN` tag, followed by 9 structured CSV rows representing the top 3 spectral peaks across the X, Y, and Z axes:

```text
I (8266) SENSOR_JEMBATAN: Diagnostik periode: error I2C = 0, tick terlambat = 1, sampel duplikat = 2 (dari 7827)
I (8270) SENSOR_JEMBATAN: fs terukur = 1000.09 Hz | resolusi bin = 0.244 Hz | jendela = 4.10 s
CSV,X,1,5.625,4.0100,14.5
CSV,X,2,11.412,1.1840,4.3
CSV,X,3,29.680,0.8921,3.2
CSV,Y,1,29.713,4.2877,7.9
CSV,Y,2,51.317,2.4105,4.4
CSV,Y,3,6.148,1.9320,3.6
CSV,Z,1,5.701,71.9294,36.2
CSV,Z,2,17.120,8.4512,4.3
CSV,Z,3,28.540,3.1104,1.6
```

### CSV Payload Schema

`CSV,<Axis>,<Rank>,<Interpolated_Freq_Hz>,<FFT_Magnitude>,<Band_Ratio>`

* **`Axis`**: Sensor measurement axis (`X`, `Y`, or `Z`).
* **`Rank`**: Peak prominence rank within the `3.0 – 300.0 Hz` search band (`1` = dominant mode, `2` = secondary, `3` = tertiary).
* **`Interpolated_Freq_Hz`**: Sub-bin peak frequency (Hz) refined via 3-point parabolic interpolation around the maximum FFT magnitude bin.
* **`FFT_Magnitude`**: Spectral peak amplitude at the detected bin.
* **`Band_Ratio`**: Ratio of the peak energy relative to the mean spectral baseline across the search band (modal prominence indicator).

---

## Experimental Bench Validation (`logs/`)

Bench validation logs recorded on November 21, 2026 (`f_s = 1,000.03 Hz` measured, `0` I2C errors, `135 ms` on-device FFT execution time), benchmarked against offline 64-bit `numpy.fft` double-precision computation on PC:

| Log File | Test Setup | Axis | ESP32 Peak (Hz) | PC Double-Precision FFT (Hz) | Error / Key Metric |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `01_uji_diam_raw.log` | Static noise floor (8 runs) | X / Y / Z | — | — | RMS Noise: `2.12 mg` (X), `2.11 mg` (Y), `3.10 mg` (Z); `0.10 g` trigger = `32.2x` Z-noise |
| `02_kantilever_L1_220mm.log` | Steel cantilever ($L_1 = 220\text{ mm}$) | Z | `5.701` | `5.701` | `0.000 Hz` (`0.000%`) diff |
| `03_kantilever_L2_140mm.log` | Steel cantilever ($L_2 = 140\text{ mm}$) | Z | `11.458` | `11.458` | `0.000 Hz` (`0.000%`) diff |
| `04_kantilever_L3_110mm.log` | Steel cantilever ($L_3 = 110\text{ mm}$) | Z | `15.096` | `15.098` | `-0.002 Hz` (`0.013%`) diff |
| `05_uji_ketuk_dudukan.log` | 3D-printed mount tap test | Y | `51.317` | `51.318` | `-0.001 Hz` (`0.002%`) diff (mount resonance check) |

---

## Getting Started: Build, Flash & Verification

### Prerequisites
* [PlatformIO Core (CLI)](https://platformio.org/install/cli) or VS Code PlatformIO IDE
* Python 3.10+ with `pyserial` and `numpy` (for running `uji.py`)

### Build & Upload Firmware
```bash
# Compile firmware with ESP-IDF v6.1.0
pio run

# Flash firmware to ESP32 via USB-C UART
pio run --target upload
```

### Serial Monitor & Spectral Verification
```bash
# Open raw serial monitor at 115,200 bps
pio device monitor -b 115200

# Run host Python verification & live CSV telemetry parser
python3 uji.py
```

---

## Team & Competition Context

* **Competition:** Innovative Bridge Design Competition (IBDC) 2027 — ICEE ITB 2027
* **Team:** **TIM 30** (*Civil Construction Club × Teknologi Rekayasa Otomasi*, Universitas Negeri Jakarta)
* **Bridge Structure:** Jembatan Bharata Kavaca (*Through Tied Arch*, 2,500 mm test span)
* **SHMS Hardware & Edge DSP Architecture:** Ananda Abila
