# ESP32 Stepper Driver Controller

PlatformIO firmware for an ESP32-based stepper motor controller using a **DRV8825** driver, a **MAX7219** 8-digit 7-segment display, a quadrature rotary encoder, and two push buttons for speed (`RPM`) and countdown timer (`MM.SS`) control.

## Features

- **Adjustable speed**: `5–300 RPM` in `5 RPM` steps (default `60 RPM`, `200` full steps/rev).
- **Countdown timer**: `00:00–99:50` (`5990 s` max) in `10 s` steps (default `01:00`).
- **8-digit MAX7219 display** over hardware SPI (no external display library):
  - Left 4 digits (`5–8`): target RPM (with decimal point on digit `5` lit in RPM edit mode).
  - Right 4 digits (`1–4`): remaining `MM.SS` time (decimal point on digit `3` blinks every `400 ms` in Timer edit mode).
- **Two-button control** with `50 ms` debounce and `800 ms` long-press detection:
  - Start / Pause button (`GPIO 32`).
  - Mode switch (short press) / Timer reset (long press) button (`GPIO 35`).
- **Interrupt-driven quadrature rotary encoder** (`GPIO 33` & `GPIO 36`).

## Hardware Pinout

| Peripheral | Signal | ESP32 GPIO | Notes |
| --- | --- | --- | --- |
| **DRV8825** | `STEP` | `25` | `5 µs` HIGH step pulse |
| **DRV8825** | `EN` | `26` | Active `LOW` (`HIGH` disables motor when stopped) |
| **DRV8825** | `DIR` | `14` | Fixed `HIGH` (change to `LOW` in `setup()` to reverse) |
| **Button (Start/Pause)** | `BTN_32_PIN` | `32` | Uses internal `INPUT_PULLUP` (active `LOW`) |
| **Button (Mode/Reset)** | `BTN_35_PIN` | `35` | Input-only pin; requires external `10 kΩ` pull-up or pull-down |
| **Rotary Encoder** | `ENC_A_PIN` (CLK) | `33` | Uses internal `INPUT_PULLUP` |
| **Rotary Encoder** | `ENC_B_PIN` (DT) | `36` (`VP`) | Input-only pin; needs pull-up on module or external `10 kΩ` |
| **MAX7219 (SPI)** | `DIN` (MOSI) | `23` | Hardware VSPI MOSI |
| **MAX7219 (SPI)** | `CLK` (SCK) | `18` | Hardware VSPI SCK |
| **MAX7219 (SPI)** | `CS` | `21` | Chip select (`1 MHz`, `MSBFIRST`, `SPI_MODE0`) |

## Controls

| Input | Action | Behavior |
| --- | --- | --- |
| **GPIO 32** | Short press | Toggle Start / Pause; if timer is `00:00`, reloads `configuredSeconds` before starting |
| **GPIO 35** | Short press | Toggle edit mode between `EDIT_RPM` and `EDIT_TIMER` |
| **GPIO 35** | Long press (`≥ 800 ms`) | Stop motor and reset `remainingSeconds` back to `configuredSeconds` |
| **Encoder** | Rotate | Adjust `targetRpm` (`±5 RPM`) or `remainingSeconds` (`±10 s`) depending on active edit mode |

## Code Workflow

### 1. Boot & Initialization (`setup()`)
1. Opens Serial at `115200` baud and configures GPIO directions/pull-ups.
2. Leaves the DRV8825 disabled (`EN_PIN = HIGH`), sets `DIR_PIN = HIGH`, and `STEP_PIN = LOW`.
3. Captures boot idle state for `btn32` (`HIGH`) and `btn35` (`digitalRead(BTN_35_PIN)`—auto-adapting to external pull-up or pull-down).
4. Seeds `prevEncAB` and attaches `CHANGE` interrupts on both `ENC_A_PIN` and `ENC_B_PIN` to `encoderISR()`.
5. Computes initial `stepIntervalUs` (`60,000,000 / (rpm * 200)`), initializes the MAX7219 (`initDisplay()`), and renders the initial `60` RPM / `01.00` screen.

### 2. Interrupt-Driven Encoder (`encoderISR()`)
- Fires on every edge (`CHANGE`) of encoder channel A or B.
- Combines `(prevEncAB << 2) | currAB` into a 4-bit index into `ENC_TABLE[16]` to accumulate quadrature counts in `encoderRaw` (`IRAM_ATTR`).

### 3. Main Non-Blocking Loop (`loop()`)

```mermaid
flowchart TD
    A["loop() start"] --> B{"BTN_32 short press?"}
    B -- "Yes & running" --> B1["setMotorRunning(false)"]
    B -- "Yes & stopped" --> B2["Reload timer if 0, setMotorRunning(true)"]
    B -- "No" --> C{"BTN_35 event?"}
    B1 --> C
    B2 --> C
    C -- "Short press" --> C1["Toggle EDIT_RPM / EDIT_TIMER"]
    C -- "Long press (800 ms)" --> C2["Stop motor & reset timer"]
    C -- "None" --> D["handleEncoder(): apply detents to RPM or Timer"]
    C1 --> D
    C2 --> D
    D --> E["Blink timer dot every 400 ms in EDIT_TIMER"]
    E --> F{"isRunning?"}
    F -- "Yes" --> G["Every 1000 ms: decrement remainingSeconds; stop at 0"]
    G --> H["Every stepIntervalUs: pulse STEP_PIN HIGH for 5 us"]
    F -- "No" --> I{"displayDirty?"}
    H --> I
    I -- "Yes" --> J["updateDisplay() via SPI & clear flag"]
    I -- "No" --> A
    J --> A
```

1. **Buttons (`pollButton`)**: Debounces (`50 ms`) and emits `1` (short press on release) or `2` (long press after `800 ms` hold).
2. **Encoder (`handleEncoder`)**: Reads `encoderRaw` inside `noInterrupts()`/`interrupts()`, divides delta by `ENC_COUNTS_PER_DETENT` (`4`), clamps RPM (`5–300`) or timer (`0–5990 s`), updates `configuredSeconds` when stopped, recalculates `stepIntervalUs`, and marks `displayDirty = true`.
3. **Timer Blink**: When `editMode == EDIT_TIMER`, toggles `timerDotBlinkOn` every `400 ms` and sets `displayDirty = true`.
4. **Motor & Countdown (`isRunning == true`)**:
   - **1-second tick (`millis()`)**: Decrements `remainingSeconds`; when it reaches `0`, calls `setMotorRunning(false)` to disable the DRV8825.
   - **Step pulse (`micros()`)**: Emits a `5 µs` `HIGH` pulse on `STEP_PIN` every `stepIntervalUs` (e.g., `5000 µs` at `60 RPM`, `1000 µs` at `300 RPM`).
5. **Display Refresh (`updateDisplay`)**: Writes digits `1–8` to the MAX7219 over SPI only when `displayDirty` is `true`, keeping SPI traffic out of idle loop iterations.

## Project Structure

```text
stepper_driver/
├── platformio.ini      # ESP32 board, COM7 upload/monitor config
├── src/
│   └── main.cpp        # Firmware source
├── stepper_driver.ino  # Original Arduino IDE sketch (reference)
└── README.md
```

## Build, Upload & Monitor (PlatformIO)

Configured in [platformio.ini](platformio.ini) for `esp32dev` on `COM7` (`upload_speed = 460800`, `monitor_speed = 115200`):

```powershell
# Build firmware
pio run

# Upload to ESP32 on COM7
pio run -t upload

# Open Serial Monitor (115200 baud on COM7)
pio device monitor
```
