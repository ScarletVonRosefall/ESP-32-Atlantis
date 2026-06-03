#include <Arduino.h>

const int PIN_DOSING_CMD = 26;
const int PIN_DOSING_ENCODER = 27;
const int PIN_TANK_LOW = 14;

const int PIN_FEEDER_CMD = 32;
const int PIN_FEEDER_SENSOR = 35;
const int PIN_HOPPER_LOW = 33;

const uint32_t SAMPLE_INTERVAL_MS = 1000;
const float DOSING_PULSES_PER_REV = 20.0f;
const float FEEDER_GRAMS_PER_PULSE = 0.1f;

volatile uint32_t dosingPulseCount = 0;
volatile uint32_t feederPulseCount = 0;

uint32_t lastSampleMs = 0;
uint32_t totalDosingPulses = 0;
uint32_t totalFeederPulses = 0;
float totalFeederGrams = 0.0f;
bool headerPrinted = false;

void IRAM_ATTR onDosingPulse() {
	dosingPulseCount++;
}

void IRAM_ATTR onFeederPulse() {
	feederPulseCount++;
}

float pulsesToRPM(uint32_t pulses, uint32_t dtMs) {
	if (dtMs == 0 || DOSING_PULSES_PER_REV <= 0.0f) return 0.0f;
	float revs = pulses / DOSING_PULSES_PER_REV;
	float minutes = dtMs / 60000.0f;
	return revs / minutes;
}

void printCsv(
	uint32_t nowMs,
	uint32_t dtMs,
	bool dosingCmd,
	bool tankLow,
	uint32_t dosingPulses,
	float dosingRpm,
	bool feederCmd,
	bool hopperLow,
	uint32_t feederPulses,
	float intervalFeederGrams
) {
	if (!headerPrinted) {
		Serial.println("ts_ms,dt_ms,dosingCmd,tankLow,dosingPulses,totalDosingPulses,dosingRpm,feederCmd,hopperLow,feederPulses,totalFeederPulses,intervalFeederG,totalFeederG");
		headerPrinted = true;
	}

	Serial.printf(
		"%lu,%lu,%d,%d,%lu,%lu,%.2f,%d,%d,%lu,%lu,%.3f,%.3f\n",
		(unsigned long)nowMs,
		(unsigned long)dtMs,
		dosingCmd ? 1 : 0,
		tankLow ? 1 : 0,
		(unsigned long)dosingPulses,
		(unsigned long)totalDosingPulses,
		dosingRpm,
		feederCmd ? 1 : 0,
		hopperLow ? 1 : 0,
		(unsigned long)feederPulses,
		(unsigned long)totalFeederPulses,
		intervalFeederGrams,
		totalFeederGrams
	);
}

void setup() {
	Serial.begin(115200);
	delay(300);

	pinMode(PIN_DOSING_CMD, INPUT_PULLUP);
	pinMode(PIN_DOSING_ENCODER, INPUT_PULLUP);
	pinMode(PIN_TANK_LOW, INPUT_PULLUP);

	pinMode(PIN_FEEDER_CMD, INPUT_PULLUP);
	pinMode(PIN_FEEDER_SENSOR, INPUT_PULLUP);
	pinMode(PIN_HOPPER_LOW, INPUT_PULLUP);

	attachInterrupt(digitalPinToInterrupt(PIN_DOSING_ENCODER), onDosingPulse, RISING);
	attachInterrupt(digitalPinToInterrupt(PIN_FEEDER_SENSOR), onFeederPulse, RISING);

	lastSampleMs = millis();
	Serial.println("Dosing + Fish Feeder monitor started");
}

void loop() {
	uint32_t now = millis();
	if (now - lastSampleMs < SAMPLE_INTERVAL_MS) return;

	uint32_t dt = now - lastSampleMs;
	lastSampleMs = now;

	bool dosingCmd = (digitalRead(PIN_DOSING_CMD) == HIGH);
	bool tankLow = (digitalRead(PIN_TANK_LOW) == LOW);
	bool feederCmd = (digitalRead(PIN_FEEDER_CMD) == HIGH);
	bool hopperLow = (digitalRead(PIN_HOPPER_LOW) == LOW);

	noInterrupts();
	uint32_t dosingPulses = dosingPulseCount;
	uint32_t feederPulses = feederPulseCount;
	dosingPulseCount = 0;
	feederPulseCount = 0;
	interrupts();

	totalDosingPulses += dosingPulses;
	totalFeederPulses += feederPulses;

	float dosingRpm = pulsesToRPM(dosingPulses, dt);
	float intervalFeederGrams = feederPulses * FEEDER_GRAMS_PER_PULSE;
	totalFeederGrams += intervalFeederGrams;

	printCsv(
		now,
		dt,
		dosingCmd,
		tankLow,
		dosingPulses,
		dosingRpm,
		feederCmd,
		hopperLow,
		feederPulses,
		intervalFeederGrams
	);
}
