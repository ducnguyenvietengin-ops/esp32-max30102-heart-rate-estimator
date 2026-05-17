# MAX30102 PPG Heart Rate Estimator

A computationally-efficient, real-time heart rate estimation firmware for the **MAX30102** optical sensor on the **ESP32** microcontroller, implemented with PlatformIO.

The algorithm is the embedded C++ implementation of the research published in:

> **"Improving Heart Rate Accuracy in MAX30102 PPG Sensor Through Optimized Filtering Algorithms"**  
> Nguyen Viet Duc, Le Hoai Dat, Le The Dung — Faculty of Electrical and Electronics Engineering, HCMUTE, 2024

---

## Table of Contents

- [Overview](#overview)
- [Algorithm Pipeline](#algorithm-pipeline)
- [Performance](#performance)
- [Hardware Setup](#hardware-setup)
- [Project Structure](#project-structure)
- [Getting Started](#getting-started)
- [Configuration Reference](#configuration-reference)
- [Serial Output Format](#serial-output-format)
- [License](#license)

---

## Overview

Standard MAX30102 libraries (e.g. the SparkFun MAX30105 library) provide only basic beat detection, which is vulnerable to:

- **Baseline drift** from respiration and finger movement
- **Impulsive artifacts** from abrupt motion
- **Dicrotic-notch false peaks** on the filtered waveform
- **Physiologically-plausible outlier RR intervals** that still produce incorrect BPM readings

This firmware addresses all four failure modes through a four-stage processing pipeline, achieving RMSE values of **2.24 BPM** and **4.05 BPM** across two test subjects compared to a commercial smartwatch reference, with a first-reading latency of approximately **5 seconds**.

---

## Algorithm Pipeline

```
Raw IR Signal
     │
     ▼
┌─────────────────────────┐
│  1. Detrending           │  Symmetric moving-average subtraction (W = 20 samples)
│     removes baseline     │  removes slow respiratory and motion-induced drift
└────────────┬────────────┘
             ▼
┌─────────────────────────┐
│  2. MF → EMA Cascade    │  Median Filter (kernel = 5) eliminates impulsive spikes
│     noise suppression    │  EMA (α = 0.25) smooths residual high-frequency noise
└────────────┬────────────┘
             ▼
┌─────────────────────────┐
│  3. Peak Detection &     │  Local maxima with prominence ≥ 20 ADC counts
│     Physiological        │  RR boundaries enforced: 250 ms ≤ RR ≤ 2000 ms
│     Validation           │  Conflict resolution: keep higher-amplitude peak
└────────────┬────────────┘
             ▼
┌─────────────────────────┐
│  4. RR Reliability       │  Amplitude criterion: peak ≥ 70% of window max (+3 pts each)
│     Scoring              │  Temporal consistency: within ±20% of dominant cluster (+4 pts)
│                          │  Only maximum-score intervals used for final BPM
└────────────┬────────────┘
             ▼
         HR (BPM)
```

The MF→EMA ordering is intentional: applying the Median Filter first prevents impulsive spikes from being temporally spread by the subsequent EMA stage.

---

## Performance

| Subject | RMSE (BPM) | MAE (BPM) | First-reading latency |
|---------|-----------|----------|----------------------|
| 1       | 2.24      | 1.80     | ~5 s                 |
| 2       | 4.05      | 2.60     | ~5 s                 |

Reference device: Xiaomi Smartwatch.  
Test conditions: resting and light activity.

Long-term stability (2 minutes, resting): **~92%** of readings within the 50–55 BPM band, standard deviation **2.1 BPM**.

---

## Hardware Setup

| Signal | ESP32 Pin | MAX30102 Pin |
|--------|-----------|--------------|
| SDA    | GPIO 21   | SDA          |
| SCL    | GPIO 22   | SCL          |
| VCC    | 3.3 V     | VIN          |
| GND    | GND       | GND          |

- I²C clock: **400 kHz** (Fast Mode)
- IR LED only — the Red LED channel is disabled in software
- Sampling rate: **100 Hz** (hardware); algorithm processes at an effective rate using a 300-sample sliding window with 20-sample step

> **Note:** The sensor requires firm, steady fingertip contact. Intermittent contact is the primary source of elevated error.

---

## Project Structure

```
ppg_hr_estimator/
├── src/
│   └── main.cpp            # Full firmware — all algorithm stages
├── lib/
│   └── README.md           # PlatformIO lib/ usage notes
├── include/
│   └── README.md           # PlatformIO include/ usage notes
├── platformio.ini          # Build configuration
└── README.md               # This file
```

---

## Getting Started

### Prerequisites

- [PlatformIO IDE](https://platformio.org/) (VS Code extension or CLI)
- ESP32 development board
- MAX30102 breakout module

### Dependencies

The following libraries are declared in `platformio.ini` and installed automatically:

| Library | Source | Purpose |
|---------|--------|---------|
| `SparkFun MAX3010x Pulse and Proximity Sensor Library` | PlatformIO Registry | Sensor driver + beat-detection baseline |

### Install & Flash

```bash
# Clone the repository
git clone https://github.com/<your-username>/ppg_hr_estimator.git
cd ppg_hr_estimator

# Build and upload (PlatformIO CLI)
pio run --target upload

# Open serial monitor at 115200 baud
pio device monitor --baud 115200
```

Or open the project folder in VS Code with the PlatformIO extension and use the **Upload** and **Monitor** toolbar buttons.

### `platformio.ini`

```ini
[env:esp32dev]
platform      = espressif32
board         = esp32dev
framework     = arduino
monitor_speed = 115200

lib_deps =
    sparkfun/SparkFun MAX3010x Pulse and Proximity Sensor Library @ ^1.1.2
```

---

## Configuration Reference

All tunable parameters are `constexpr` constants at the top of `main.cpp`.  
No recompilation of library code is required — edit only these values:

| Constant | Default | Description |
|----------|---------|-------------|
| `WINDOW_SIZE` | `300` | Sliding window depth (samples). 300 = 3 s at 100 Hz |
| `STEP_SIZE` | `20` | Samples collected before window advances |
| `IR_MIN_VALID` | `50000` | Minimum IR ADC count for valid finger contact |
| `DETREND_HALF_WIN` | `10` | Half-width of detrending moving-average (samples) |
| `EMA_ALPHA` | `0.25` | EMA smoothing coefficient α (0 = no smoothing, 1 = no history) |
| `PROMINENCE_MIN` | `20.0` | Minimum peak prominence in ADC counts |
| `RR_MIN_MS` | `250.0` | Minimum valid RR interval (ms) |
| `RR_MAX_MS` | `2000.0` | Maximum valid RR interval (ms) |
| `AMP_RATIO_MIN` | `0.70` | Fraction of window max that a peak must exceed |
| `SCORE_AMPLITUDE` | `3` | Points per qualifying peak (amplitude criterion) |
| `SCORE_CONSISTENCY` | `4` | Points for passing temporal consistency criterion |
| `CONSISTENCY_BAND` | `0.20` | ±fractional tolerance band for RR cluster membership |

---

## Serial Output Format

Output is emitted once per window step (every 20 samples ≈ every 200 ms at 100 Hz):

```
HR_BPM
74.3
75.1
74.8
--
75.0
```

- Values in BPM, one per line — compatible with the **Arduino Serial Plotter**
- `--` indicates the pipeline did not find enough valid peaks in the current window (normal during the first ~3 s warm-up period)

---

## License

This project is released under the [MIT License](LICENSE).

If you use this algorithm in academic work, please cite the original paper:

```
Nguyen Viet Duc, Le Hoai Dat, and Le The Dung,
"Improving Heart Rate Accuracy in MAX30102 PPG Sensor Through Optimized Filtering Algorithms,"
Faculty of Electrical and Electronics Engineering, HCMUTE, Ho Chi Minh City, Vietnam, 2024.
```