# ESP32 Stepper Driver Controller

Non-blocking **PlatformIO** firmware for an **ESP32** stepper motor controller with a **DRV8825** driver, **MAX7219** 8-digit 7-segment display, quadrature rotary encoder, and dual push-button interface for speed (`RPM`) and countdown timer (`MM.SS`) control.

---

## Table of Contents

- [Overview & Features](#overview--features)
- [Hardware & Wiring](#hardware--wiring)
- [Display Layout & Controls](#display-layout--controls)
- [Code Workflow](#code-workflow)
- [Configuration Constants](#configuration-constants)
- [Getting Started (PlatformIO)](#getting-started-platformio)
- [Project Structure](#project-structure)
- [Troubleshooting](#troubleshooting)

---

## Overview & Features

- **Precision Step Timing**: Non-blocking `micros()` step pulse generator (`5 µs` `HIGH` pulse) supporting `5–300 RPM` in `5 RPM` increments (default `60 RPM`, `200` full steps/rev).
- **Countdown Timer**: `00:00–99:50` (`5990 s` max) adjustable in `10 s` increments (default `01:00`), automatically disabling the DRV8825 when the timer expires.
- **Direct MAX7219 SPI Driver**: Uses hardware VSPI (`1 MHz`, Code B decode) with dirty-flag updates—no external display library required.
- **Interrupt-Driven Rotary Encoder**: Dual-edge (`CHANGE`) quadrature state-table decoding in IRAM (`IRAM_ATTR`).
- **Debounced Dual Buttons**: Software debounce (`50 ms`) and long-press detection (`800 ms`) with boot-time idle polarity detection on `GPIO 35`.
- **Serial Diagnostics**: Prints mode changes, RPM/timer updates, motor state, and timer completion at `115200` baud.

---

## Hardware & Wiring

### Required Components

- **ESP32 DevKit** (`esp32dev` / ESP-WROOM-32)
- **DRV8825** stepper motor driver + bipolar stepper motor (`200` steps/rev full-step)
- **MAX7219** 8-digit 7-segment LED display module
- **Quadrature rotary encoder** (EC11 or module)
- **2× tactile push buttons** + external `10 kΩ` resistors where noted below

### Pinout Table

| Peripheral | Signal | ESP32 GPIO | Pin Mode / Electrical Notes |
| --- | --- | --- | --- |
| **DRV8825** | `STEP` | `25` | `OUTPUT` — `5 µs` `HIGH` pulse per step (DRV8825 min `1.9 µs`) |
| **DRV8825** | `EN` | `26` | `OUTPUT` — Active `LOW` (`HIGH` disables outputs on stop/boot) |
| **DRV8825** | `DIR` | `14` | `OUTPUT` — Fixed `HIGH` (change to `LOW` in `setup()` to reverse) |
| **Button (Start/Pause)** | `BTN_32_PIN` | `32` | `INPUT_PULLUP` — Wire button to `GND` (active `LOW`) |
| **Button (Mode/Reset)** | `BTN_35_PIN` | `35` | `INPUT` — **Input-only GPIO (no internal pull-up/down)**; requires external `10 kΩ` pull-up or pull-down |
| **Rotary Encoder** | `ENC_A_PIN` (`CLK`) | `33` | `INPUT_PULLUP` — Internal pull-up enabled |
| **Rotary Encoder** | `ENC_B_PIN` (`DT`) | `36` (`VP`) | `INPUT` — **Input-only GPIO (no internal pull-up)**; needs pull-up on module or external `10 kΩ` to `3.3V` |
| **MAX7219 (VSPI)** | `DIN` (`MOSI`) | `23` | Hardware SPI MOSI |
| **MAX7219 (VSPI)** | `CLK` (`SCK`) | `18` | Hardware SPI SCK |
| **MAX7219 (VSPI)** | `CS` (`LOAD`) | `21` | `OUTPUT` — Chip select (`1 MHz`, `MSBFIRST`, `SPI_MODE0`) |

> [!IMPORTANT]
> `GPIO 35` and `GPIO 36` on ESP32 are **input-only** and lack internal pull-up/pull-down resistors. Never leave them floating: `GPIO 35` samples its idle level at boot (`btn35.idleState`), and `GPIO 36` requires a module or external `10 kΩ` pull-up for reliable quadrature edges.

---

## Display Layout & Controls

### MAX7219 8-Digit Display Map

```text
  Left 4 Digits (RPM)             Right 4 Digits (Countdown MM.SS)
+-------+-------+-------+-------+ +-------+-------+-------+-------+
| Dig 8 | Dig 7 | Dig 6 | Dig 5 | | Dig 4 | Dig 3 | Dig 2 | Dig 1 |
|   _   |   _   |   6   |   0 . | |   0   |   1 . |   0   |   0   |
+-------+-------+-------+-------+ +-------+-------+-------+-------+
                              ^                   ^
               Lit DP = EDIT_RPM mode     Solid DP in EDIT_RPM;
                                          Blinks (400 ms) in EDIT_TIMER
```

- Leading zeros on digits `6–8` (RPM) are blanked using MAX7219 Code B blank (`0x0F`).

### User Controls

| Input | Gesture | Action |
| --- | --- | --- |
| **Start / Pause (`GPIO 32`)** | Short press | Starts or pauses motor. If timer is `00:00`, reloads `configuredSeconds` before starting. |
| **Mode / Reset (`GPIO 35`)** | Short press | Switches edit target between `EDIT_RPM` and `EDIT_TIMER`. |
| **Mode / Reset (`GPIO 35`)** | Long press (`≥ 800 ms`) | Stops motor and resets `remainingSeconds` to `configuredSeconds`. |
| **Rotary Encoder (`GPIO 33/36`)** | Rotate CW / CCW | Adjusts `targetRpm` (`±5 RPM`, clamped `5–300`) or `remainingSeconds` (`±10 s`, clamped `0–5990 s`). |

---

## Code Workflow

### 1. Startup Sequence (`setup()`)

1. Initializes `Serial` (`115200` baud) and configures `STEP_PIN`, `DIR_PIN`, `EN_PIN`, buttons, and encoder pins.
2. Sets safe motor idle states: `EN_PIN = HIGH` (driver disabled), `DIR_PIN = HIGH`, `STEP_PIN = LOW`.
3. Captures initial button idle states (`btn32` = `HIGH`; `btn35` = `digitalRead(BTN_35_PIN)` to support either pull-up or pull-down wiring).
4. Reads initial encoder `(A, B)` state into `prevEncAB` and attaches `CHANGE` interrupts on both pins to `encoderISR()`.
5. Computes `stepIntervalUs = 60,000,000 / (targetRpm * STEPS_PER_REV)`, configures the MAX7219 (`initDisplay()`), and renders the default `60 RPM` / `01.00` screen.

### 2. Quadrature Encoder ISR (`encoderISR()`)

- Executes in IRAM (`IRAM_ATTR`) on every rising/falling edge of `ENC_A_PIN` or `ENC_B_PIN`.
- Forms a 4-bit transition index `(prevEncAB << 2) | currAB` and adds `ENC_TABLE[index]` (`-1`, `0`, or `+1`) to `encoderRaw`.

### 3. Main Non-Blocking Loop (`loop()`)

```mermaid
flowchart TD
    A["loop() iteration"] --> B{"GPIO 32 short press?"}
    B -- "Yes & running" --> B1["setMotorRunning(false): EN=HIGH"]
    B -- "Yes & stopped" --> B2["Reload timer if 0; setMotorRunning(true): EN=LOW"]
    B -- "No" --> C{"GPIO 35 event?"}
    B1 --> C
    B2 --> C
    C -- "Short press" --> C1["Toggle EDIT_RPM / EDIT_TIMER"]
    C -- "Long press (800 ms)" --> C2["Stop motor & reset remainingSeconds"]
    C -- "None" --> D["handleEncoder(): convert detents to RPM or Timer"]
    C1 --> D
    C2 --> D
    D --> E["In EDIT_TIMER: toggle separator dot every 400 ms"]
    E --> F{"isRunning?"}
    F -- "Yes" --> G["Every 1000 ms: decrement remainingSeconds; stop at 0"]
    G --> H["Every stepIntervalUs: 5 us HIGH pulse on STEP_PIN"]
    F -- "No" --> I{"displayDirty?"}
    H --> I
    I -- "Yes" --> J["updateDisplay() over SPI & clear displayDirty"]
    I -- "No" --> A
    J --> A
```

- **Step Pulse Timing**: `stepIntervalUs` ranges from `60,000 µs` (`5 RPM` ≈ `16.67 steps/s`) to `1,000 µs` (`300 RPM` = `1000 steps/s`). If a loop iteration lags by more than `2 × stepIntervalUs`, `lastStepUs` resyncs to `nowUs` to avoid burst catch-up pulses.
- **Dirty-Flag Display Updates**: `updateDisplay()` only runs when `displayDirty` is set (input change, 1-second tick, or 400 ms edit blink), avoiding unnecessary SPI transfers during stepping.

### Serial Output Reference (`115200` baud)

- Startup: `Ready: D32=Start/Pause, D35=Mode(short)/Reset(long), Encoder=Adjust`
- Motor state: `Motor STARTED`, `Motor STOPPED`, `Timer finished!`
- User actions: `Mode: EDIT RPM`, `Mode: EDIT TIMER`, `Timer RESET`, `RPM: <val>`, `Timer (s): <val>`

---

## Configuration Constants

Edit these constants at the top of [src/main.cpp](src/main.cpp) to tune hardware behavior:

| Constant | Default | Description |
| --- | --- | --- |
| `STEPS_PER_REV` | `200` | Motor steps per revolution (`200` for `1.8°` full-step; multiply if using microstepping) |
| `STEP_HIGH_US` | `5` | `STEP` pulse `HIGH` duration in microseconds |
| `MIN_RPM` / `MAX_RPM` | `5` / `300` | Allowed speed bounds |
| `RPM_STEP` | `5` | RPM delta per encoder detent |
| `TIMER_STEP_SEC` | `10` | Timer delta per encoder detent (seconds) |
| `MAX_TIMER_SEC` | `5990` | Maximum timer (`99:50`) |
| `ENC_COUNTS_PER_DETENT` | `4` | Quadrature transitions per physical click (set to `2` for half-step encoders) |
| `DEBOUNCE_MS` | `50` | Button debounce interval |
| `LONG_PRESS_MS` | `800` | Hold duration to trigger long press on `GPIO 35` |

---

## Getting Started (PlatformIO)

[platformio.ini](platformio.ini) targets `esp32dev` on `COM7` (`upload_speed = 460800`, `monitor_speed = 115200`).

```powershell
# Build firmware
pio run

# Build and flash to ESP32 on COM7
pio run -t upload

# Open Serial Monitor (115200 baud on COM7)
pio device monitor

# Clean build artifacts
pio run -t clean
```

---

## Project Structure

```text
stepper_driver/
├── .gitignore          # Ignores .pio/ and IDE metadata
├── platformio.ini      # PlatformIO environment (esp32dev, COM7)
├── README.md           # Documentation & code workflow
├── src/
│   └── main.cpp        # Active PlatformIO firmware
└── stepper_driver.ino  # Original Arduino IDE sketch (reference)
```

---

## Troubleshooting

- **Wrong serial port**: Update `upload_port` and `monitor_port` in [platformio.ini](platformio.ini) if your USB-UART bridge enumerates on a port other than `COM7` (check with `pio device list`).
- **Upload fails / packet header errors**: Hold the ESP32 `BOOT` button during connection, or lower `upload_speed` in [platformio.ini](platformio.ini) from `460800` to `115200`.
- **Encoder skips or double-counts**: Change `ENC_COUNTS_PER_DETENT` in [src/main.cpp](src/main.cpp) from `4` to `2` (or verify the pull-up on `GPIO 36`).
- **Random mode/reset triggers**: Ensure `GPIO 35` has an external `10 kΩ` pull-up or pull-down resistor connected.
