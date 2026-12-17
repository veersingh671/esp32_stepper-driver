#include <Arduino.h>
#include <SPI.h>

// DRV8825 stepper pins
#define STEP_PIN 25
#define EN_PIN   26
#define DIR_PIN  14

// Push button pins
#define BTN_35_PIN 35 // Mode (short press) / Reset (long press) - requires external 10k resistor
#define BTN_32_PIN 32 // Start / Pause (internal pull-up, active LOW)

// Rotary encoder pins
#define ENC_A_PIN  33 // Rotary encoder A / CLK (internal pull-up enabled)
#define ENC_B_PIN  36 // Rotary encoder B / DT (VP, input-only: needs pull-up on module or external 10k)

// MAX7219 8-digit 7-segment display pins (SPI)
constexpr uint8_t DIN_PIN = 23;
constexpr uint8_t CLK_PIN = 18;
constexpr uint8_t CS_PIN  = 21;

// Stepper & control settings
constexpr uint16_t STEPS_PER_REV         = 200;  // Full step (M0/M1/M2 unconnected)
constexpr uint16_t STEP_HIGH_US          = 5;    // DRV8825 minimum HIGH pulse is 1.9 us
constexpr uint16_t MIN_RPM               = 5;
constexpr uint16_t MAX_RPM               = 300;
constexpr uint16_t RPM_STEP              = 5;    // RPM change per encoder click
constexpr uint16_t TIMER_STEP_SEC        = 10;   // Timer change per encoder click (seconds)
constexpr uint16_t MAX_TIMER_SEC         = 5990; // 99:50 max
constexpr int      ENC_COUNTS_PER_DETENT = 4;    // Set to 2 if your encoder needs 2 clicks per step

// Button debounce & long-press settings
constexpr unsigned long DEBOUNCE_MS    = 50;
constexpr unsigned long LONG_PRESS_MS  = 800;

struct ButtonState {
  uint8_t pin;
  int idleState;
  int lastStableState;
  int lastReading;
  unsigned long lastBounceMs;
  unsigned long pressStartMs;
  bool longHandled;
};

ButtonState btn32 = { BTN_32_PIN, HIGH, HIGH, HIGH, 0, 0, false };
ButtonState btn35 = { BTN_35_PIN, HIGH, HIGH, HIGH, 0, 0, false };

// Quadrature rotary encoder state
const int8_t ENC_TABLE[16] = { 0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0 };
volatile uint8_t prevEncAB = 0;
volatile int32_t encoderRaw = 0;
int32_t lastHandledEnc = 0;

// Application state
enum EditMode { EDIT_RPM, EDIT_TIMER };
EditMode editMode = EDIT_RPM;

uint16_t targetRpm         = 60;  // Default 60 RPM
uint16_t configuredSeconds = 60;  // Default 01:00
uint16_t remainingSeconds  = 60;
bool     isRunning         = false;
bool     displayDirty      = true;

// Timing trackers
uint32_t      stepIntervalUs   = 5000;
unsigned long lastStepUs       = 0;
unsigned long lastTimerTickMs  = 0;
unsigned long lastBlinkMs      = 0;
bool          timerDotBlinkOn  = true;

// Function prototypes
uint32_t calcStepIntervalUs(uint16_t rpm);
void writeRegister(uint8_t address, uint8_t value);
void updateDisplay();
void initDisplay();
void setMotorRunning(bool run);
uint8_t pollButton(ButtonState &btn);
void handleEncoder();

void IRAM_ATTR encoderISR() {
  uint8_t currAB = (digitalRead(ENC_A_PIN) << 1) | digitalRead(ENC_B_PIN);
  uint8_t index = (prevEncAB << 2) | currAB;
  encoderRaw += ENC_TABLE[index];
  prevEncAB = currAB;
}

uint32_t calcStepIntervalUs(uint16_t rpm) {
  if (rpm == 0) return 0;
  return 60000000UL / ((uint32_t)rpm * STEPS_PER_REV);
}

void writeRegister(uint8_t address, uint8_t value) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(address);
  SPI.transfer(value);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
}

void updateDisplay() {
  // Left 4 digits (5..8): RPM; decimal point on digit 5 indicates RPM edit mode
  uint16_t rpm = targetRpm;
  for (uint8_t i = 0; i < 4; i++) {
    uint8_t digit = 5 + i;
    uint8_t val = (rpm == 0 && i > 0) ? 0x0F : (rpm % 10);
    rpm /= 10;
    if (i == 0 && editMode == EDIT_RPM) {
      val |= 0x80; // Light DP on rightmost RPM digit while editing RPM
    }
    writeRegister(digit, val);
  }

  // Right 4 digits (1..4): MM.SS countdown timer
  uint16_t mins = remainingSeconds / 60;
  uint16_t secs = remainingSeconds % 60;
  bool showTimerDot = (editMode == EDIT_TIMER) ? timerDotBlinkOn : true;

  writeRegister(4, mins / 10);
  writeRegister(3, (mins % 10) | (showTimerDot ? 0x80 : 0x00));
  writeRegister(2, secs / 10);
  writeRegister(1, secs % 10);
}

void initDisplay() {
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);
  SPI.begin(CLK_PIN, -1, DIN_PIN, CS_PIN);

  writeRegister(0x0F, 0x00); // Display test off
  writeRegister(0x0C, 0x00); // Shutdown while configuring
  writeRegister(0x09, 0xFF); // Code B decode on all 8 digits
  writeRegister(0x0B, 0x07); // Scan all 8 digits
  writeRegister(0x0A, 0x08); // Brightness: 0-15

  for (uint8_t digit = 1; digit <= 8; digit++) {
    writeRegister(digit, 0x0F); // Blank
  }

  writeRegister(0x0C, 0x01); // Normal operation (wake display up)
}

void setMotorRunning(bool run) {
  if (run && remainingSeconds > 0 && targetRpm > 0) {
    isRunning = true;
    stepIntervalUs = calcStepIntervalUs(targetRpm);
    lastStepUs = micros();
    lastTimerTickMs = millis();
    digitalWrite(EN_PIN, LOW); // Enable DRV8825
    Serial.println("Motor STARTED");
  } else {
    isRunning = false;
    digitalWrite(EN_PIN, HIGH); // Disable DRV8825 when stopped
    Serial.println("Motor STOPPED");
  }
}

// Returns: 0 = no event, 1 = short press released, 2 = long press triggered
uint8_t pollButton(ButtonState &btn) {
  int reading = digitalRead(btn.pin);
  unsigned long now = millis();

  if (reading != btn.lastReading) {
    btn.lastBounceMs = now;
    btn.lastReading = reading;
  }

  if ((now - btn.lastBounceMs) >= DEBOUNCE_MS) {
    if (reading != btn.lastStableState) {
      btn.lastStableState = reading;
      if (reading != btn.idleState) {
        btn.pressStartMs = now;
        btn.longHandled = false;
      } else if (!btn.longHandled) {
        return 1; // Short press
      }
    } else if (btn.lastStableState != btn.idleState && !btn.longHandled) {
      if ((now - btn.pressStartMs) >= LONG_PRESS_MS) {
        btn.longHandled = true;
        return 2; // Long press
      }
    }
  }
  return 0;
}

void handleEncoder() {
  noInterrupts();
  int32_t raw = encoderRaw;
  interrupts();

  int32_t diff = raw - lastHandledEnc;
  int32_t steps = diff / ENC_COUNTS_PER_DETENT;
  if (steps == 0) return;

  lastHandledEnc += steps * ENC_COUNTS_PER_DETENT;

  if (editMode == EDIT_RPM) {
    int32_t nextRpm = (int32_t)targetRpm + (steps * RPM_STEP);
    if (nextRpm < MIN_RPM) nextRpm = MIN_RPM;
    if (nextRpm > MAX_RPM) nextRpm = MAX_RPM;

    if ((uint16_t)nextRpm != targetRpm) {
      targetRpm = (uint16_t)nextRpm;
      stepIntervalUs = calcStepIntervalUs(targetRpm);
      displayDirty = true;
      Serial.print("RPM: ");
      Serial.println(targetRpm);
    }
  } else {
    int32_t nextSec = (int32_t)remainingSeconds + (steps * TIMER_STEP_SEC);
    if (nextSec < 0) nextSec = 0;
    if (nextSec > MAX_TIMER_SEC) nextSec = MAX_TIMER_SEC;

    if ((uint16_t)nextSec != remainingSeconds) {
      remainingSeconds = (uint16_t)nextSec;
      if (!isRunning) {
        configuredSeconds = remainingSeconds;
      }
      displayDirty = true;
      Serial.print("Timer (s): ");
      Serial.println(remainingSeconds);
    }
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(EN_PIN, OUTPUT);

  pinMode(BTN_35_PIN, INPUT);        // External pull-up/pull-down required on GPIO 35
  pinMode(BTN_32_PIN, INPUT_PULLUP); // Internal pull-up enabled on GPIO 32

  pinMode(ENC_A_PIN, INPUT_PULLUP);  // Internal pull-up enabled on GPIO 33
  pinMode(ENC_B_PIN, INPUT);         // GPIO 36 (VP) has no internal pull-up

  digitalWrite(EN_PIN, HIGH);  // Start disabled until user presses Start (D32)
  digitalWrite(DIR_PIN, HIGH); // Single direction (change to LOW to reverse)
  digitalWrite(STEP_PIN, LOW);

  // Capture idle states at boot (supports either external pull-up or pull-down on D35)
  btn32.idleState = HIGH;
  btn32.lastStableState = digitalRead(BTN_32_PIN);
  btn32.lastReading = btn32.lastStableState;

  btn35.idleState = digitalRead(BTN_35_PIN);
  btn35.lastStableState = btn35.idleState;
  btn35.lastReading = btn35.idleState;

  prevEncAB = (digitalRead(ENC_A_PIN) << 1) | digitalRead(ENC_B_PIN);
  attachInterrupt(digitalPinToInterrupt(ENC_A_PIN), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B_PIN), encoderISR, CHANGE);

  stepIntervalUs = calcStepIntervalUs(targetRpm);
  initDisplay();
  updateDisplay();

  delay(200);
  Serial.println("Ready: D32=Start/Pause, D35=Mode(short)/Reset(long), Encoder=Adjust");
}

void loop() {
  // 1. Start / Pause button (D32)
  if (pollButton(btn32) == 1) {
    if (isRunning) {
      setMotorRunning(false);
    } else {
      if (remainingSeconds == 0) {
        remainingSeconds = configuredSeconds;
        displayDirty = true;
      }
      setMotorRunning(true);
    }
  }

  // 2. Switch Edit Mode (short press D35) / Reset Timer (long press D35)
  uint8_t btn35Event = pollButton(btn35);
  if (btn35Event == 1) {
    editMode = (editMode == EDIT_RPM) ? EDIT_TIMER : EDIT_RPM;
    timerDotBlinkOn = true;
    lastBlinkMs = millis();
    displayDirty = true;
    Serial.println(editMode == EDIT_RPM ? "Mode: EDIT RPM" : "Mode: EDIT TIMER");
  } else if (btn35Event == 2) {
    setMotorRunning(false);
    remainingSeconds = configuredSeconds;
    displayDirty = true;
    Serial.println("Timer RESET");
  }

  // 3. Rotary encoder adjustment (D33 / D36)
  handleEncoder();

  // 4. Blink timer separator dot when in EDIT_TIMER mode
  if (editMode == EDIT_TIMER && (millis() - lastBlinkMs) >= 400) {
    lastBlinkMs = millis();
    timerDotBlinkOn = !timerDotBlinkOn;
    displayDirty = true;
  }

  // 5. Countdown timer tick & stepper pulse generation
  if (isRunning) {
    unsigned long nowMs = millis();
    if ((nowMs - lastTimerTickMs) >= 1000) {
      lastTimerTickMs += 1000;
      if (remainingSeconds > 0) {
        remainingSeconds--;
        displayDirty = true;
      }
      if (remainingSeconds == 0) {
        setMotorRunning(false);
        Serial.println("Timer finished!");
      }
    }

    unsigned long nowUs = micros();
    if ((nowUs - lastStepUs) >= stepIntervalUs) {
      lastStepUs = ((nowUs - lastStepUs) > (stepIntervalUs * 2)) ? nowUs : (lastStepUs + stepIntervalUs);
      digitalWrite(STEP_PIN, HIGH);
      delayMicroseconds(STEP_HIGH_US);
      digitalWrite(STEP_PIN, LOW);
    }
  }

  // 6. Refresh MAX7219 only when needed
  if (displayDirty) {
    updateDisplay();
    displayDirty = false;
  }
}
