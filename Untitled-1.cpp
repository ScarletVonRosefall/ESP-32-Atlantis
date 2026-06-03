/*
  ESP32 Dosing Motor Monitor with Volume Control
  
  Features:
  - Tracks motor RPM via encoder/hall pulses
  - Calculates dispensed volume from motor revolutions
  - Target dose control with auto-stop
  - Motor current monitoring
  - Tank low-level detection
  - Comprehensive alarm system
  
  Alarms:
  - STALL: commanded ON but no pulses
  - OVERCURRENT
  - DRY_TANK
  - STUCK_ON: motor activity while command OFF
  - TARGET_REACHED: dose complete
  
  Commands via Serial:
  - "start <mL>"  - start dosing (e.g., "start 250")
  - "stop"        - stop dosing
  - "reset"       - reset volume counter
  - "cal <mL>"    - calibrate mL per revolution
*/

#include <Arduino.h>

// ---------- Pin Mapping ----------
const int PIN_MOTOR_CMD      = 26;  // HIGH = motor commanded ON (can be output for auto-control)
const int PIN_ENCODER        = 27;  // pulse input from hall/encoder
const int PIN_CURRENT_SENSE  = 34;  // ADC input (ESP32 input-only pin)
const int PIN_TANK_LOW_SW    = 14;  // LOW = tank low
const int PIN_ALARM_OUT      = 2;   // LED/buzzer/relay driver
const int PIN_MOTOR_ENABLE   = 25;  // optional: direct motor control output

// ---------- Motor & Dosing Calibration ----------
float PULSES_PER_REV = 20.0f;       // encoder pulses per motor revolution
float ML_PER_REV     = 0.5f;        // milliliters dispensed per motor revolution
                                    // Calibrate by running motor for N revs and measuring output

// ---------- Current Sensor Calibration ----------
const float ADC_VREF = 3.3f;
const int   ADC_MAX  = 4095;
float currentZeroV = 1.65f;         // sensor output at 0A
float mV_per_A     = 185.0f;        // ACS712-5A: 185mV/A, ACS712-20A: 100mV/A, ACS712-30A: 66mV/A

// ---------- Alarm Thresholds ----------
float OVERCURRENT_A       = 1.50f;  // tune for your motor (typical dosing motor: 0.5-2A)
float STUCK_ON_CURRENT_A  = 0.15f;  // activity threshold while OFF
float MIN_RPM_WHEN_ON     = 5.0f;   // below this => likely stalled

const uint32_t SAMPLE_PERIOD_MS    = 8000;  // 8 second interval for dose tracking
const uint32_t STARTUP_GRACE_MS    = 3000; // ignore stall during startup
const uint32_t STUCK_ON_CONFIRM_MS = 3000;

// ---------- Dosing Control ----------
bool autoControlEnabled = true;     // set false if using external motor controller
float targetDoseML = 0.0f;          // target volume in mL (0 = continuous/manual mode)
float currentVolumeML = 0.0f;       // accumulated volume this session
bool dosingActive = false;
bool targetReached = false;

// ---------- State ----------
volatile uint32_t encoderPulses = 0;
uint32_t lastSampleMs = 0;
uint32_t runStartMs = 0;
uint32_t stuckOnStartMs = 0xFFFFFFFF;  // use max value as "unset" sentinel
bool motorWasOn = false;

// Alarms (current state)
bool alarmStall = false;
bool alarmOverCurrent = false;
bool alarmDryTank = false;
bool alarmStuckOn = false;

// Alarm state tracking (for detecting changes)
bool prevAlarmStall = false;
bool prevAlarmOverCurrent = false;
bool prevAlarmDryTank = false;
bool prevAlarmStuckOn = false;

void IRAM_ATTR onEncoderPulse() {
  encoderPulses++;
}

float readCurrentA(uint16_t samples = 200) {
  // AC current sensing - RMS calculation
  double sumSq = 0.0;
  for (uint16_t i = 0; i < samples; i++) {
    int raw = analogRead(PIN_CURRENT_SENSE);
    float v = (raw * ADC_VREF) / ADC_MAX;
    float dv = v - currentZeroV;
    sumSq += (dv * dv);
    delayMicroseconds(200);
  }
  float vrms = sqrt(sumSq / samples);
  return (vrms * 1000.0f) / mV_per_A;
}

float computeRPM(uint32_t pulses, uint32_t dtMs) {
  if (dtMs == 0 || PULSES_PER_REV <= 0.0f) return 0.0f;
  float revs = pulses / PULSES_PER_REV;
  float minutes = dtMs / 60000.0f;
  return revs / minutes;
}

float pulsesToML(uint32_t pulses) {
  if (PULSES_PER_REV <= 0.0f) return 0.0f;
  float revs = pulses / PULSES_PER_REV;
  return revs * ML_PER_REV;
}

void setMotor(bool enable) {
  if (autoControlEnabled) {
    digitalWrite(PIN_MOTOR_ENABLE, enable ? HIGH : LOW);
  }
}

void startDose(float mL) {
  targetDoseML = mL;
  currentVolumeML = 0.0f;
  dosingActive = true;
  targetReached = false;
  setMotor(true);
  Serial.printf(">>> Starting dose: %.2f mL\n", mL);
}

void stopDose() {
  dosingActive = false;
  setMotor(false);
  Serial.printf(">>> Stopped. Total dispensed: %.2f mL\n", currentVolumeML);
}

void resetVolume() {
  currentVolumeML = 0.0f;
  targetReached = false;
  Serial.println(">>> Volume counter reset.");
}

void updateAlarmOutput() {
  bool anyAlarm = alarmStall || alarmOverCurrent || alarmDryTank || alarmStuckOn || targetReached;
  digitalWrite(PIN_ALARM_OUT, anyAlarm ? HIGH : LOW);
}

void printStatus(bool cmdOn, bool tankLow, uint32_t pulses, float rpm, float currentA, float deltaMl) {
  Serial.println("========== DOSING MOTOR STATUS ==========");
  Serial.printf("Motor State:      %s\n", cmdOn ? "ON" : "OFF");
  Serial.printf("Dosing Active:    %s\n", dosingActive ? "YES" : "NO");
  Serial.printf("Tank Low:         %s\n", tankLow ? "YES" : "NO");
  Serial.printf("Encoder Pulses:   %lu (interval)\n", (unsigned long)pulses);
  Serial.printf("Motor RPM:        %.2f\n", rpm);
  Serial.printf("Current (A):      %.3f\n", currentA);
  Serial.printf("Interval Volume:  %.3f mL\n", deltaMl);
  Serial.printf("Total Volume:     %.3f mL", currentVolumeML);
  if (targetDoseML > 0.0f) {
    Serial.printf(" / %.2f mL (%.1f%%)\n", targetDoseML, (currentVolumeML/targetDoseML)*100.0f);
  } else {
    Serial.println(" (continuous mode)");
  }
  Serial.printf("Alarms: STALL=%d OC=%d DRY=%d STUCK=%d TARGET=%d\n",
                alarmStall, alarmOverCurrent, alarmDryTank, alarmStuckOn, targetReached);
  Serial.println("==========================================\n");
}

void processSerialCommands() {
  if (!Serial.available()) return;
  
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toLowerCase();
  
  if (cmd.startsWith("start ")) {
    float dose = cmd.substring(6).toFloat();
    if (dose > 0.0f) {
      startDose(dose);
    } else {
      Serial.println("ERROR: Invalid dose amount");
    }
  }
  else if (cmd == "stop") {
    stopDose();
  }
  else if (cmd == "reset") {
    resetVolume();
  }
  else if (cmd.startsWith("cal ")) {
    ML_PER_REV = cmd.substring(4).toFloat();
    Serial.printf(">>> Calibration updated: %.4f mL/rev\n", ML_PER_REV);
  }
  else if (cmd == "help") {
    Serial.println("\n=== Commands ===");
    Serial.println("start <mL>  - Start dosing (e.g., 'start 250')");
    Serial.println("stop        - Stop dosing");
    Serial.println("reset       - Reset volume counter");
    Serial.println("cal <mL>    - Set mL per revolution");
    Serial.println("help        - Show this help\n");
  }
  else {
    Serial.println("Unknown command. Type 'help' for commands.");
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PIN_MOTOR_CMD, INPUT_PULLUP);
  pinMode(PIN_ENCODER, INPUT_PULLUP);
  pinMode(PIN_CURRENT_SENSE, INPUT);
  pinMode(PIN_TANK_LOW_SW, INPUT_PULLUP);
  pinMode(PIN_ALARM_OUT, OUTPUT);
  digitalWrite(PIN_ALARM_OUT, LOW);
  
  // Only configure motor enable pin if auto-control is enabled
  if (autoControlEnabled) {
    pinMode(PIN_MOTOR_ENABLE, OUTPUT);
    digitalWrite(PIN_MOTOR_ENABLE, LOW);
  }

  analogReadResolution(12);
  attachInterrupt(digitalPinToInterrupt(PIN_ENCODER), onEncoderPulse, RISING);

  Serial.println("\n========================================");
  Serial.println("ESP32 Dosing Motor Monitor v2.0");
  Serial.println("With Volume Tracking & Auto-Stop");
  Serial.println("========================================");
  Serial.printf("Calibration: %.2f pulses/rev, %.4f mL/rev\n", PULSES_PER_REV, ML_PER_REV);
  Serial.println("Type 'help' for commands.\n");
}

void loop() {
  uint32_t now = millis();
  
  // Process serial commands
  processSerialCommands();
  
  // Sample motor parameters at regular intervals
  if (now - lastSampleMs < SAMPLE_PERIOD_MS) return;
  uint32_t dt = now - lastSampleMs;
  lastSampleMs = now;

  // Read inputs
  bool cmdOn = (digitalRead(PIN_MOTOR_CMD) == HIGH) || dosingActive;
  bool tankLow = (digitalRead(PIN_TANK_LOW_SW) == LOW);

  noInterrupts();
  uint32_t pulses = encoderPulses;
  encoderPulses = 0;
  interrupts();

  float rpm = computeRPM(pulses, dt);
  float currentA = readCurrentA();
  float deltaMl = pulsesToML(pulses);
  
  // Update volume counter (only if motor is running normally with no alarms)
  if (cmdOn && !alarmDryTank && !alarmStall && !alarmOverCurrent) {
    currentVolumeML += deltaMl;
  }

  // Check if target dose reached
  if (dosingActive && targetDoseML > 0.0f && currentVolumeML >= targetDoseML) {
    targetReached = true;
    stopDose();
    Serial.println(">>> TARGET DOSE REACHED!");
  }

  // Track motor state changes
  if (cmdOn && !motorWasOn) runStartMs = now;
  motorWasOn = cmdOn;

  // ===== Alarm Logic =====
  
  // Dry tank
  alarmDryTank = cmdOn && tankLow;
  if (alarmDryTank && !prevAlarmDryTank && dosingActive) {
    stopDose();
    Serial.println("!!! ALARM: DRY TANK - Dosing stopped");
  }

  // Overcurrent
  alarmOverCurrent = cmdOn && (currentA > OVERCURRENT_A);
  if (alarmOverCurrent && !prevAlarmOverCurrent && dosingActive) {
    stopDose();
    Serial.println("!!! ALARM: OVERCURRENT - Dosing stopped");
  }

  // Stall: commanded ON, not dry tank, startup grace passed, RPM too low
  if (cmdOn && !alarmDryTank) {
    bool graceDone = (now - runStartMs) > STARTUP_GRACE_MS;
    alarmStall = graceDone && (rpm < MIN_RPM_WHEN_ON);
    if (alarmStall && !prevAlarmStall && dosingActive) {
      stopDose();
      Serial.println("!!! ALARM: MOTOR STALLED - Dosing stopped");
    }
  } else {
    alarmStall = false;
  }

  // Stuck ON: command OFF but motor still active (RPM or current)
  bool activeWhileOff = (!cmdOn) && (rpm > MIN_RPM_WHEN_ON || currentA > STUCK_ON_CURRENT_A);
  if (activeWhileOff) {
    if (stuckOnStartMs == 0xFFFFFFFF) stuckOnStartMs = now;
    alarmStuckOn = (now - stuckOnStartMs) > STUCK_ON_CONFIRM_MS;
    if (alarmStuckOn && !prevAlarmStuckOn) {
      Serial.println("!!! ALARM: MOTOR STUCK ON - Check relay/driver");
    }
  } else {
    stuckOnStartMs = 0xFFFFFFFF;
    alarmStuckOn = false;
  }
  
  // Update previous alarm states for next cycle
  prevAlarmStall = alarmStall;
  prevAlarmOverCurrent = alarmOverCurrent;
  prevAlarmDryTank = alarmDryTank;
  prevAlarmStuckOn = alarmStuckOn;

  updateAlarmOutput();
  printStatus(cmdOn, tankLow, pulses, rpm, currentA, deltaMl);
}
