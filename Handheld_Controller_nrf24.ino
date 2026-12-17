/*
  Slotcar Handheld Controller - JBS System
  Board:   Arduino Nano
  Version: 3.0
*/

/*
  ================= PIN ASSIGNMENTS =================
  pinBrake           -> A0  (brake/coast potmeter)
  pinCurve           -> A1  (curve potmeter)
  pinCE              -> A2  (NRF24 CE)
  pinCSN             -> A3  (NRF24 CSN)
  pinRearPush        -> A4  (rear button)
  pinTopPush         -> A5  (top button)
  pinTrigger         -> A6  (hall trigger input)
  pinNoiseSeed       -> A7  (random seed input)
  pinTopLed          -> D2  (NRF connection: off/blink/on)
  pinTopLed2         -> D3  (Function Led)
  ServoCalibration   -> D9  (Servo Calibration)
  SPI MOSI           -> D11 
  SPI MISO           -> D12
  SPI SCK            -> D13
*/

#include <SPI.h>
#include <RF24.h>
#include <EEPROM.h>
#include <math.h>
#include "handheld_config.h"
#if CALIB_SERVO_TRIGER //Lab mode only, not needed in production
#include <Servo.h>
#include <string.h>
#endif

// --- BOARD AUTO-DETECTION ---
// dbuezas/lgt8fx defines -DARDUINO_AVR_LARDU_328E (build.board=AVR_LARDU_328E).
// Arduino AVR core defines ARDUINO_AVR_NANO for the Nano board.
// Both cores define __AVR_ATmega328P__, so that macro cannot be used to tell them apart.
#if defined(ARDUINO_AVR_LARDU_328E)
  #define HANDHELD_BOARD_LGT8F328 1
  #define HANDHELD_CPU_MHZ        32
#elif defined(ARDUINO_AVR_NANO)
  #define HANDHELD_BOARD_NANO     1
  #define HANDHELD_CPU_MHZ        16
#elif F_CPU == 32000000L
  #define HANDHELD_BOARD_LGT8F328 1
  #define HANDHELD_CPU_MHZ        32
#elif F_CPU == 16000000L
  #define HANDHELD_BOARD_NANO     1
  #define HANDHELD_CPU_MHZ        16
#else
  #error "Unsupported board. Select Arduino Nano (16 MHz) or LGT8F328 (32 MHz)."
#endif


// --- CONFIGURATION (versions / features) ---
const char* FIRMWARE_VERSION = "261111 001";
int rawMin = 512, rawMax = 512;  // No values from EEPROM

// --- CONFIGURATION (serial / debug flags) ---
bool DEBUG_MODE = false;
bool DEBUG_LAB = false; //Only to be used when just testing the hall sensor/magnet/trigger action outside of a fully built controller
bool DEBUG_POT = false;
bool DEBUG_NRF = false;
bool DEBUG_TRIGGER = false;
bool DEBUG_HALL = true;
bool nrfAvailable = true; //Must be true for controller to work as intended.
int CONTROLLER_ID;

// Calibration curve functions removed - mechanical setup now provides sufficient linearity

// --- CONFIGURABLE PARAMETERS (values + brief purpose) ---
const int noiseCancellation = 3;                 // ADC within this of rawMin → treat as rawMin (noise)
const int inputDeltaSteps = 10;                    // Min. pot-ADC-step for log / activity (POTCAL)
const int MIN_HALL_CHANGE = 5;                     // Min. |ΔHall| for HALL-debug line (DEBUG_MODE+DEBUG_HALL)
// Deadzone system: percentage-based deadzones  
const float deadZoneZero = 1.5f;                     // Percentage of total range added to zero signal for deadzone
const float deadZoneMax = 1.0f;                      // Percentage of total range removed from max signal for deadzone
const int modeSwitchZeroExtra = 10;                // Extra margin only CAL/VMIN zero-check (top long press)
const unsigned long CONNECT_LINK_OK_MS = 15000;       // Runtime: LED/link stable as long as TX OK within this (ms)
const unsigned long CONNECT_DISCOVERY_TIMEOUT_MS = 30000; // Total NRF-connect timeout (ms)
const unsigned long LINK_UNHEALTHY_MS = 8000;      // No successful runtime-TX → link broken (ms)
const uint8_t LINK_TX_FAIL_MAX = 25;               // Consecutive failed runtime-TX before link-lost
const unsigned long LINK_RESTORE_GRACE_MS = 5000;  // After ACK: no link-lost (recovery time)
const unsigned long LINK_RELINK_REQ_MS = 400;      // Interval CONNECT_REQ during session-relink
const unsigned long LINK_HANDSHAKE_RETRY_MS = 1500; // Retry REQ after missed CONFIRM/ACK (ms)
const unsigned long vKickDuration = 250;           // Duration power-kick after gas (ms)
const int vKickPercent = 15;                       // Kick strength as % of 127
const int vKickValue = (127 * vKickPercent) / 100; // Derived kick in TX steps
const unsigned long servoSignalCutOff = 1000;      // Time after a servo command before the signal is disabled (ms)
const unsigned long LONG_PRESS_MS = 2000;          // Top long = CAL / vMin context (ms)
const unsigned long SHORT_PRESS_MIN_MS = 50;      // Top short = NRF; below this no mode (ms)
const unsigned long IDLE_TIMEOUT_MS = 6000;      // No activity → POTCAL exits mode (ms)
const unsigned long VMIN_TIMEOUT_MS = 8000;      // No activity → vMin exits mode (ms)
const int TRIGGER_CAL_MIN_SPAN = 40;               // Min. Hall-span to allow CAL-save
const int vMinMaxSpeedStep = 15;                   // vMax for vMin (speedstep 0-15, any speedstep possible)
// VMIN_OFFSET_PERCENT removed - no longer needed with speedstep method
const int DEBUG_TRIGGER_IN_HYST = 5;               // Minimum |ΔIN| for printing a trigger debug line
const int DEBUG_TRIGGER_TX_HYST = 4;               // Minimum |ΔTX| for printing a trigger debug line (brake pump paused)
const int DEBUG_TRIGGER_RAW_HYST = 5;            // Minimum |ΔRaw| for printing Raw in debug
const unsigned long brakeDelay = 400;             // Max brake pump session duration (ms)
const unsigned long coastDelayMaxMs = 400;        // Coast: max time for brake step 10 (ms)
const int BRAKE_PUMP_ON_TX = 25;                    // TX during "pump on" (approximately LinIN level); 0–127
const int BRAKE_PUMP_OFF_TX = 0;
const unsigned long BRAKE_PUMP_CYCLE_MS = 120;   // Complete pump cycle duration (ms) - slower for noticeable effect
const int BRAKE_PUMP_LIN_EXIT = 30;              // LinIN together with IN>... to end brake hold
const int BRAKE_PUMP_HOLD_CLEAR_IN_MIN = 6;      // See LIN_EXIT (equalised IN threshold)
const int BRAKE_PUMP_IN_EQUALIZED_CLEAR = 32;    // Equalised IN >= this value releases the brake hold
const int BRAKE_PUMP_IN_ABS_CAP = 96;            // Very high equalised IN releases the hold
const int BRAKE_PUMP_STEP_MAX_INDEX = 4;         // Last brake pot index for pump (below position 5)
const int BRAKE_PUMP_SESSION_REARM_IN = 2;       // IN > this: new brake pump session allowed
const int BRAKE_PUMP_SESSION_REARM_LIN = 15;     // LinIN > this: likewise re-arm after timeout
const float COAST_STEPS_REF = 125.0f;            // Reference number of TX steps over Tmax (coast ramp)

// --- vMin state ---
int vMinSpeedStep = 0;  // 0=no vMin, 1-15=minimum speedstep (now any speedstep)
uint32_t gVMinLastActivityMs = 0;
int vMinPreviewSpeedStep = 0;  // Current speedstep during vMin calibration mode

/** Effective vMin for driving / vMin TX preview: convert speedstep to a TX value. */
static int vMinEffectiveTX() {
  if (vMinSpeedStep <= 0) return 0;
  return (int)(127.0f * (float)vMinSpeedStep / 15.0f + 0.5f);
}

// --- NRF OBJECT & VARIABLES ---
RF24 nrf(pinCE, pinCSN); 
uint8_t currentChannel = 116;
uint8_t currentPipeIndex = 0;
uint32_t lastRuntimeOkMs = 0;
uint32_t lastHeartbeatMs = 0;
uint32_t lastPairReqMs = 0;
uint32_t lastRelinkReqMs = 0;
uint32_t lastLinkHealthyMs = 0;
uint32_t connectModeStartMs = 0;
uint32_t connectLastActivityMs = 0;
bool hasConnectedSession = false;
bool nrfSessionKnown = false;
uint8_t linkedRaceChannel = 0;
bool nrfSessionRelink = false;
bool nrfAutoRelinking = false;
uint8_t linkTxFailStreak = 0;
uint32_t lastSessionRestoreMs = 0;

// Protocol opcodes
const uint8_t PKT_CONNECT_REQ     = 0xA1;
const uint8_t PKT_CONNECT_OFFER   = 0xA2;
const uint8_t PKT_CONNECT_CONFIRM = 0xA3;
const uint8_t PKT_CONNECT_ACK     = 0xA4;
const uint8_t PKT_CONNECT_REJECT  = 0xA5;
const uint8_t PKT_HEARTBEAT    = 0xB1;
const uint8_t NRF_PAIR_CHANNEL = 100;
const uint8_t NRF_DEFAULT_RACE_CHANNEL = 116;

// --- STATE MACHINE ---
enum Mode {
  RIJDEN,
  CAL_MODE,
  NRF_MODE,
  VMIN_MODE,
  POTCAL_MODE
#if CALIB_SERVO_TRIGER
  , SERVO_CAL_MODE
#endif
};
Mode currentMode = RIJDEN;

#if CALIB_SERVO_TRIGER
Servo servoCalibration;
enum ServoCalibrationPhase { SERVO_CAL_IDLE, SERVO_CAL_WAITING };
ServoCalibrationPhase servoCalibrationPhase = SERVO_CAL_IDLE;
int servoCalibrationMaxAngle = SERVO_CALIBRATION_DEFAULT_MAX_DEG;
int servoCalibrationAngle = 0;
int servoCalibrationHallMin = 1023;
int servoCalibrationHallMax = 0;
int servoCalibrationHallMinAngle = 0;
int servoCalibrationHallMaxAngle = 0;
uint8_t servoCalibrationShakeMoves = 0;
bool servoCalibrationShaking = false;
uint32_t servoCalibrationWaitStartedMs = 0;
uint32_t servoOneShotTimeoutMs = 0;
bool servoOneShotTimeoutActive = false;
int servoCalibrationRestHall = 0;
char servoCalibrationCommand[24];
uint8_t servoCalibrationCommandLength = 0;
#endif

// Calculate deadzone counts from percentage (replaces idleJitterWindow)
int getDeadzoneCounts() {
  int range = abs(rawMax - rawMin);
  if (range <= 0) return 8;  // Fallback to old value if no range
  return (int)((float)range * deadZoneZero / 100.0f + 0.5f);
}

// Abstract travel linearization; Hall direction/range are handled upstream.
float linearizeHallSensor(float normalizedInput) {
  static const float travelLut[] = {
      0.000f, 0.111f, 0.222f, 0.333f, 0.444f,
      0.556f, 0.667f, 0.778f, 0.889f, 1.000f};
  static const float outputLut[] = {
      0.000f, 0.143f, 0.233f, 0.361f, 0.472f,
      0.574f, 0.668f, 0.758f, 0.844f, 1.000f};
  const int lutSize = sizeof(travelLut) / sizeof(travelLut[0]);
  float t = constrain(normalizedInput, 0.0f, 1.0f);

  if (t <= travelLut[0]) return outputLut[0];
  if (t >= travelLut[lutSize - 1]) return outputLut[lutSize - 1];

  for (int i = 1; i < lutSize; i++) {
    if (t <= travelLut[i]) {
      float span = travelLut[i] - travelLut[i - 1];
      float fraction = (t - travelLut[i - 1]) / span;
      return outputLut[i - 1] +
             fraction * (outputLut[i] - outputLut[i - 1]);
    }
  }
  return outputLut[lutSize - 1];
}

int raw;
int gHallRawAdc = 0;
int brakeStep = 0;
int brakeRawAdc = 0;
int curveRawAdc = 0;

unsigned long modeTimer = 0;    
int curveStep = 0;
int currentSpeed = 0;

/** This `loop`: TX from brake pump → no IN/LinIN/TX/Raw debug line (only Brake start/end). */
bool gDebugSuppressTriggerTxLine = false;

bool topReleased = false, topPressed = false, rearReleased = false, rearPressed = false;
bool topButtonState = HIGH, rearButtonState = HIGH;
bool modeLock = false;
bool calIgnoreFirstRearRelease = false;
bool calCaptureNeedsReset = false;
bool potCalIgnoreFirstRearRelease = false;

/** Default pot-ADC range while no pot calibration has been saved. */
const int POT_ADC_EFFECTIVE_MIN = 0;
const int POT_ADC_EFFECTIVE_MAX = 765;

int potBrakeMin = POT_ADC_EFFECTIVE_MIN;
int potBrakeMax = POT_ADC_EFFECTIVE_MAX;
int potCurveMin = POT_ADC_EFFECTIVE_MIN;
int potCurveMax = POT_ADC_EFFECTIVE_MAX;

/** Knots from rest to full throttle; sized for the maximum triggerTraverse (45° = 10). */
int calArray[TRIGGER_CAL_ARRAY_MAX];

// === HALL SENSOR CURVE MAPPING TABLE ===
// Lookup table for mapping Hall sensor percentage to speed step
// Columns 2-10 represent nine different curve characteristics
// Column 6 (curveStep 4) = linear, 2-5 = exponential (concave), 7-10 = logarithmic (convex)
const float HALL_CURVE_TABLE[16][11] = {
  // Step, Col1,    Col2,     Col3,     Col4,      Col5,     Col6,      Col7,     Col8,     Col9,     Col10
  {0,     0.00,    0.00,     0.00,     0.00,      0.00,     0.00,      0.00,     0.00,     0.00,     0.00},
  {1,     0.15,    0.125,    0.1,      0.083333,  0.07,     0.066667,  0.058333, 0.05,     0.0375,   0.025},
  {2,     0.3,     0.25,     0.2,      0.166667,  0.13,     0.133333,  0.116667, 0.1,      0.075,    0.05},
  {3,     0.45,    0.375,    0.3,      0.25,      0.20,     0.2,       0.175,    0.15,     0.1125,   0.075},
  {4,     0.6,     0.5,      0.4,      0.333333,  0.27,     0.266667,  0.233333, 0.2,      0.15,     0.1},
  {5,     0.65,    0.575,    0.5,      0.416667,  0.33,     0.333333,  0.291667, 0.25,     0.1875,   0.125},
  {6,     0.7,     0.625,    0.55,     0.475,     0.40,     0.4,       0.35,     0.3,      0.225,    0.15},
  {7,     0.75,    0.675,    0.6,      0.533333,  0.47,     0.466667,  0.408333, 0.35,     0.2625,   0.175},
  {8,     0.8,     0.725,    0.65,     0.591667,  0.53,     0.533333,  0.466667, 0.4,      0.3,      0.2},
  {9,     0.85,    0.775,    0.7,      0.65,      0.60,     0.6,       0.525,    0.45,     0.3375,   0.225},
  {10,    0.875,   0.8125,   0.75,     0.708333,  0.67,     0.666667,  0.583333, 0.5,      0.375,    0.25},
  {11,    0.9,     0.85,     0.8,      0.766667,  0.73,     0.733333,  0.666667, 0.6,      0.5,      0.4},
  {12,    0.925,   0.8875,   0.85,     0.825,     0.80,     0.8,       0.75,     0.7,      0.625,    0.55},
  {13,    0.95,    0.925,    0.9,      0.883333,  0.87,     0.866667,  0.833333, 0.8,      0.75,     0.7},
  {14,    0.975,   0.9625,   0.95,     0.941667,  0.93,     0.933333,  0.916667, 0.9,      0.9,      0.9},
  {15,    1.0,     1.0,      1.0,      1.0,       1.0,      1.0,       1.0,      1.0,      1.0,      1.0}
};

uint8_t crc8Simple(const uint8_t* data, uint8_t len) {
  uint8_t c = 0;
  for (uint8_t i = 0; i < len; i++) c ^= data[i];
  return c;
}

void setWritingPipeByIndex(uint8_t idx) {
  if (idx > 5) idx = 0;
  currentPipeIndex = idx;
  uint64_t pipe = basePipe + idx;
  nrf.openWritingPipe(pipe);
  nrf.openReadingPipe(1, pipe);
}

int readAnalogStable(uint8_t pin) {
  analogRead(pin); // Discard the first sample after switching channels
  return analogRead(pin);
}

/** Simple linear mapping: ADC [aMin..aMax] -> 11 equal bins with steps 0…10. */
static int adcToPotStep11(int adcRaw, int aMin, int aMax) {
  if (aMax <= aMin) return 0;
  int a = constrain(adcRaw, aMin, aMax);
  long span = (long)(aMax - aMin + 1);
  long x = (long)(a - aMin);
  long bin = x * (long)POT_STEP_COUNT / span; // 0..11
  if (bin >= POT_STEP_COUNT) bin = POT_STEP_MAX_INDEX;      // 11 -> 10
  return (int)constrain(bin, 0L, (long)POT_STEP_MAX_INDEX);
}

bool triggerAtZeroForModes(int* outDistAbs = nullptr);
void handlePotCalibrationMode();
void loadPotCalibration();
void savePotCalibration(int bMin, int bMax, int cMin, int cMax);
void blinkBothLeds(uint8_t count, uint16_t onMs, uint16_t offMs);
#if CALIB_SERVO_TRIGER
void handleServoCalibrationSerial();
void handleServoCalibrationMode();
#endif
static void rebuildTriggerCalArrays();

/** CAL/vMin/POTCAL on topLed2; mirror to topLed only when `!topLed2Present`. */
static void statusLedsMirror(int level) {
  if (topLed2Present) {
    digitalWrite(pinTopLed2, level);
  } else {
    digitalWrite(pinTopLed, level);
    digitalWrite(pinTopLed2, level);
  }
}

// vMin LED pattern: (speedstep+1) pulses, speedstep 0 = 1 pulse.
static void handheldVMinTopLedPattern(uint32_t now) {
  const uint16_t ON_MS = 220;
  const uint16_t GAP_MS = 200;
  const uint16_t PAUSE_MS = 550;
  uint8_t stepIdx = (uint8_t)constrain(vMinSpeedStep, 0, vMinMaxSpeedStep);
  uint8_t blinkCount = (uint8_t)(stepIdx + 1);  // speedstep 0=1 pulse, 1=2 pulses, etc.
  uint32_t burstLen = (uint32_t)blinkCount * ON_MS + (uint32_t)(blinkCount - 1) * GAP_MS;
  uint32_t cycleLen = burstLen + PAUSE_MS;
  uint32_t t = now % cycleLen;
  if (t >= burstLen) {
    statusLedsMirror(LOW);
    return;
  }
  uint32_t unit = (uint32_t)ON_MS + GAP_MS;
  uint32_t inner = t % unit;
  statusLedsMirror(inner < ON_MS ? HIGH : LOW);
}

static void markLinkHealthy() {
  uint32_t now = millis();
  lastLinkHealthyMs = now;
  lastRuntimeOkMs = now;
}

static void touchConnectActivity() {
  if (connectModeStartMs != 0) {
    connectLastActivityMs = millis();
  }
}

static void updateNrfLinkLed(uint32_t now) {
  if (currentMode == NRF_MODE) {
    digitalWrite(pinTopLed, ((now / 250) % 2) ? HIGH : LOW);
    return;
  }

  bool linkOk = hasConnectedSession && linkedRaceChannel != 0 &&
                lastLinkHealthyMs != 0 &&
                (now - lastLinkHealthyMs <= CONNECT_LINK_OK_MS);
  bool restoring = nrfAutoRelinking;

  if (restoring) {
    digitalWrite(pinTopLed, ((now / 120) % 2) ? HIGH : LOW);
  } else if (linkOk) {
    digitalWrite(pinTopLed, HIGH);
  } else {
    digitalWrite(pinTopLed, LOW);
  }
}

void updateConnectLed() {
  uint32_t now = millis();

  if (currentMode == CAL_MODE) {
    statusLedsMirror(((now / 100) % 2) ? HIGH : LOW);
    updateNrfLinkLed(now);
    return;
  }
  if (currentMode == VMIN_MODE) {
    handheldVMinTopLedPattern(now);
    updateNrfLinkLed(now);
    return;
  }
  // VMIN ready state: LED blinks to indicate "ready to enter VMIN mode"
  if (modeLock && currentMode == RIJDEN) {
    statusLedsMirror(((now / 200) % 2) ? HIGH : LOW);  // Fast blink = ready
    updateNrfLinkLed(now);
    return;
  }
  if (currentMode == POTCAL_MODE) {
    statusLedsMirror(((now / 120) % 2) ? HIGH : LOW);
    updateNrfLinkLed(now);
    return;
  }

  digitalWrite(pinTopLed2, LOW);
  updateNrfLinkLed(now);
}

void loadPotCalibration() {
  byte potCheck;
  EEPROM.get(EEPROM_POT_CHECK_ADDR, potCheck);
  if (potCheck == POT_MAGIC_BYTE) {
    EEPROM.get(EEPROM_POT_BRAKE_MIN_ADDR, potBrakeMin);
    EEPROM.get(EEPROM_POT_BRAKE_MAX_ADDR, potBrakeMax);
    EEPROM.get(EEPROM_POT_CURVE_MIN_ADDR, potCurveMin);
    EEPROM.get(EEPROM_POT_CURVE_MAX_ADDR, potCurveMax);
  } else {
    potBrakeMin = POT_ADC_EFFECTIVE_MIN;
    potBrakeMax = POT_ADC_EFFECTIVE_MAX;
    potCurveMin = POT_ADC_EFFECTIVE_MIN;
    potCurveMax = POT_ADC_EFFECTIVE_MAX;
  }

  if (potBrakeMax <= potBrakeMin) {
    potBrakeMin = POT_ADC_EFFECTIVE_MIN;
    potBrakeMax = POT_ADC_EFFECTIVE_MAX;
  }
  if (potCurveMax <= potCurveMin) {
    potCurveMin = POT_ADC_EFFECTIVE_MIN;
    potCurveMax = POT_ADC_EFFECTIVE_MAX;
  }

  if (DEBUG_MODE) {
    Serial.print(F("[POT] Brake min/max: "));
    Serial.print(potBrakeMin);
    Serial.print(F("/"));
    Serial.println(potBrakeMax);
    Serial.print(F("[POT] Curve min/max: "));
    Serial.print(potCurveMin);
    Serial.print(F("/"));
    Serial.println(potCurveMax);
  }
}

void savePotCalibration(int bMin, int bMax, int cMin, int cMax) {
  potBrakeMin = bMin;
  potBrakeMax = bMax;
  potCurveMin = cMin;
  potCurveMax = cMax;
  EEPROM.put(EEPROM_POT_BRAKE_MIN_ADDR, potBrakeMin);
  EEPROM.put(EEPROM_POT_BRAKE_MAX_ADDR, potBrakeMax);
  EEPROM.put(EEPROM_POT_CURVE_MIN_ADDR, potCurveMin);
  EEPROM.put(EEPROM_POT_CURVE_MAX_ADDR, potCurveMax);
  EEPROM.update(EEPROM_POT_CHECK_ADDR, POT_MAGIC_BYTE);
}

void blinkBothLeds(uint8_t count, uint16_t onMs, uint16_t offMs) {
  for (uint8_t i = 0; i < count; i++) {
    statusLedsMirror(HIGH);
    delay(onMs);
    statusLedsMirror(LOW);
    delay(offMs);
  }
}

void setup() {
  Serial.begin(38400);
  
  // Always show boot info (not just in DEBUG_MODE)
  Serial.println(F("   "));
  Serial.println(F("=== JBS Handheld Boot ==="));
  Serial.print(F("Firmware: "));
  Serial.println(FIRMWARE_VERSION);
  
  nrfAvailable = nrf.begin();
  
  // Always show NRF status (not just in DEBUG_MODE)
  Serial.print(F("NRF24 Module: "));
  Serial.println(nrfAvailable ? F("FOUND") : F("NOT FOUND"));
  
  if (DEBUG_MODE) {
    Serial.println(F("DEBUG_MODE enabled"));
  }
  // NRF status already shown above

  if (nrfAvailable) {
    nrf.setDataRate(RF24_250KBPS); 
    nrf.setPALevel(RF24_PA_MAX);
    nrf.setAutoAck(true);
    nrf.setRetries(4, 15);
    nrf.enableDynamicPayloads();   
    nrf.setChannel(currentChannel);
    setWritingPipeByIndex(0);
    nrf.startListening();
  }

  // Always show basic config (not just in DEBUG_MODE)
  Serial.print(F("Controller ID: "));
  Serial.println(CONTROLLER_ID);
  Serial.print(F("NRF channel: "));
  Serial.println(currentChannel);
  
  if (DEBUG_MODE) {
    Serial.println(F("Additional debug info will follow..."));
  }

  pinMode(pinTopPush, INPUT_PULLUP);
  pinMode(pinRearPush, INPUT_PULLUP);
  pinMode(pinTopLed, OUTPUT);
  pinMode(pinTopLed2, OUTPUT);
  pinMode(pinBrake, INPUT);
  pinMode(pinCurve, INPUT);
  digitalWrite(pinTopLed, LOW);
  digitalWrite(pinTopLed2, LOW);

  if (digitalRead(pinRearPush) == LOW) {
    currentMode = POTCAL_MODE;
    potCalIgnoreFirstRearRelease = true;
    if (DEBUG_MODE) {
      Serial.println(F("[POT] ENTER POT-CAL (rear held at boot/reset)"));
      Serial.println(F("[POT] HOWTO:"));
      Serial.println(F("[POT]  1) Sweep BRAKE fully min<->max a few times"));
      Serial.println(F("[POT]  2) Sweep CURVE fully min<->max a few times"));
      Serial.println(F("[POT]  3) Release rear once (ignored, safety)"));
      Serial.println(F("[POT]  4) Press+release rear again to SAVE and exit"));
      Serial.println(F("[POT] LEDs: topLed + topLed2 blink while calibrating"));
    }
  }

  if (DEBUG_LAB) {
    // Keep compile-time rawMin/rawMax; ignore EEPROM trigger cal
    Serial.print(F("Trigger Cal: DEBUG_LAB rest="));
    Serial.print(rawMin);
    Serial.print(F(" gas="));
    Serial.print(rawMax);
    Serial.print(F(" span="));
    Serial.println(abs(rawMax - rawMin));
  } else {
    // Simplified check without calibration curve
    int eMin = 512, eMax = 512;
    byte check;
    EEPROM.get(100, check);
    
    if (check == 0x42) {
      EEPROM.get(0, eMin);
      EEPROM.get(sizeof(int), eMax);
      
      if (abs(eMax - eMin) >= TRIGGER_CAL_MIN_SPAN) {
        rawMin = eMin;
        rawMax = eMax;

        // Always show calibration data (not just in DEBUG_MODE)
        Serial.print(F("Trigger Cal: rest="));
        Serial.print(rawMin);
        Serial.print(F(" gas="));
        Serial.print(rawMax);
        Serial.print(F(" span="));
        Serial.println(abs(rawMax - rawMin));
      } else {
        rawMin = 512;
        rawMax = 512;

        // Always show calibration issue (not just in DEBUG_MODE)
        Serial.print(F("Trigger Cal: INVALID span ("));
        Serial.print(abs(eMax - eMin));
        Serial.println(F(") - using defaults"));
      }
    } else {
      rawMin = 512;
      rawMax = 512;
      Serial.println(F("Trigger Cal: EEPROM empty - using defaults 512/512"));
    }
  }


}

void loop() {
  readButtons();      
  updateSettings(); 
#if CALIB_SERVO_TRIGER
  handleServoCalibrationSerial();
  updateServoOneShotTimeout();
#endif
  int adcHallRaw = readAnalogStable(pinTrigger);
  gHallRawAdc = adcHallRaw;
  int adcHall = (abs(adcHallRaw - rawMin) <= noiseCancellation) ? rawMin : adcHallRaw;
  raw = adcHall;
  
  // Check if trigger is active before calculating speed
  bool triggerActive = !triggerInBottomDeadzone(adcHall);
  currentSpeed = calculateDrivingSpeed(adcHall, triggerActive);

  bool servoCalibrationActive = false;
#if CALIB_SERVO_TRIGER
  servoCalibrationActive = currentMode == SERVO_CAL_MODE;
#endif

  switch (currentMode) {
    case RIJDEN:     
      checkTransitions(); 
      break;
    case CAL_MODE:   
      handleCalibrationMode(); 
      break;
    case VMIN_MODE:
      handleVMinMode();
      break;
    case NRF_MODE:    
      handleNrfConnect(); 
      break;
    case POTCAL_MODE:
      handlePotCalibrationMode();
      break;
#if CALIB_SERVO_TRIGER
    case SERVO_CAL_MODE:
      handleServoCalibrationMode();
      break;
#endif
  }

  if (!servoCalibrationActive && currentMode == RIJDEN) {
    handleNRFCommunication(currentSpeed, rearButtonState == LOW);
  } else if (!servoCalibrationActive &&
             (currentMode == CAL_MODE || currentMode == VMIN_MODE || currentMode == POTCAL_MODE)) {
    int txHold = 0;
    if (currentMode == VMIN_MODE) {
      // NEW: Use normal trigger calculation in vMin mode for real-time feedback
      txHold = currentSpeed;  // Use calculated speed from trigger+curves
    }
    handleNRFCommunication(txHold, rearButtonState == LOW);
  }

  handleDebugLogs();
  debugNRFStatus();
  updateConnectLed();
  
  topPressed = false; 
  topReleased = false;
  rearPressed = false;
  rearReleased = false;
}

// --- NRF LOGIC ---

void regenerateControllerId();

static bool completeConnectSession(const uint8_t* ack) {
  if (ack[0] != PKT_CONNECT_ACK || ack[1] != (uint8_t)CONTROLLER_ID) return false;
  if (ack[5] != crc8Simple(ack, 5)) return false;

  bool wasRelink = nrfSessionRelink;
  bool alreadyLinked = hasConnectedSession &&
                       linkedRaceChannel == ack[3] &&
                       currentPipeIndex == ack[4] &&
                       !wasRelink &&
                       lastLinkHealthyMs != 0 &&
                       (millis() - lastLinkHealthyMs <= CONNECT_LINK_OK_MS);
  if (alreadyLinked) {
    return false;
  }

  linkedRaceChannel = ack[3];
  currentChannel = linkedRaceChannel;
  nrf.setChannel(currentChannel);
  setWritingPipeByIndex(ack[4]);
  currentMode = RIJDEN;
  connectModeStartMs = 0;
  connectLastActivityMs = 0;
  lastHeartbeatMs = 0;
  markLinkHealthy();
  hasConnectedSession = true;
  nrfSessionKnown = true;
  nrfSessionRelink = false;
  nrfAutoRelinking = false;
  linkTxFailStreak = 0;
  lastSessionRestoreMs = millis();
  touchConnectActivity();
  if (DEBUG_NRF) {
    Serial.print(wasRelink ? F("NRF CONNECT_ACK(relink) slot=") : F("NRF CONNECT_ACK slot="));
    Serial.print(ack[2]);
    Serial.print(F(" pipe="));
    Serial.print(ack[4]);
    Serial.print(F(" ch="));
    Serial.println(currentChannel);
  }
  return true;
}

static bool processConnectReject(const uint8_t* response) {
  if (response[0] != PKT_CONNECT_REJECT) return false;
  if (response[1] != (uint8_t)CONTROLLER_ID) return false;
  if (response[2] != crc8Simple(response, 2)) return false;
  regenerateControllerId();
  touchConnectActivity();
  if (DEBUG_NRF) {
    Serial.print(F("NRF CONNECT_REJECT -> new id="));
    Serial.println(CONTROLLER_ID);
  }
  return true;
}

static bool processConnectOffer(const uint8_t* response) {
  if (response[0] != PKT_CONNECT_OFFER) return false;
  if (response[4] != crc8Simple(response, 4)) return false;

  uint8_t offeredNonce = response[1];
  uint8_t offeredRaceCh = response[2];
  uint8_t offeredSlot = response[3];
  if (offeredSlot < 6) {
    setWritingPipeByIndex(offeredSlot);
  }
  linkedRaceChannel = offeredRaceCh;
  touchConnectActivity();
  if (DEBUG_NRF) {
    Serial.print(F("NRF CONNECT_OFFER nonce="));
    Serial.print(offeredNonce);
    Serial.print(F(" slot="));
    Serial.print(offeredSlot);
    Serial.print(F(" raceCh="));
    Serial.println(offeredRaceCh);
  }
  uint8_t confirm[4] = {PKT_CONNECT_CONFIRM, (uint8_t)CONTROLLER_ID, offeredNonce, 0};
  confirm[3] = crc8Simple(confirm, 3);
  nrf.stopListening();
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    if (nrf.write(&confirm, 4)) break;
    delay(2);
  }
  nrf.startListening();
  return true;
}

static void pollNrfConnectPackets(bool* outChannelLocked, uint32_t* outConfirmSentAtMs) {
  uint8_t drained = 0;
  while (nrf.available() && drained < 8) {
    uint8_t response[8];
    uint8_t len = nrf.getDynamicPayloadSize();
    if (len == 0 || len > sizeof(response)) {
      uint8_t junk;
      nrf.read(&junk, 1);
      drained++;
      continue;
    }
    nrf.read(&response, len);
    drained++;

    if (len == 3 && response[0] == PKT_CONNECT_REJECT) {
      processConnectReject(response);
    } else if (len == 5 && response[0] == PKT_CONNECT_OFFER) {
      if (outChannelLocked && *outChannelLocked) {
        continue;
      }
      if (processConnectOffer(response)) {
        if (outChannelLocked) *outChannelLocked = true;
        if (outConfirmSentAtMs) *outConfirmSentAtMs = millis();
      }
    } else if (len == 6 && response[0] == PKT_CONNECT_ACK) {
      if (completeConnectSession(response)) {
        if (outChannelLocked) *outChannelLocked = false;
      }
    }
  }
}

static void sendRelinkReq() {
  uint8_t req[3] = {PKT_CONNECT_REQ, (uint8_t)CONTROLLER_ID, 0};
  req[2] = crc8Simple(req, 2);
  nrf.stopListening();
  for (uint8_t attempt = 0; attempt < 3; attempt++) {
    if (nrf.write(&req, 3)) break;
    delay(2);
  }
  nrf.startListening();
  lastRelinkReqMs = millis();
}

static void pollConnectHandshake(bool* locked, uint32_t* confirmAt, uint8_t passes) {
  for (uint8_t i = 0; i < passes; i++) {
    pollNrfConnectPackets(locked, confirmAt);
    if (currentMode != NRF_MODE || hasConnectedSession) break;
    if (i + 1 < passes) delay(2);
  }
}

static bool linkRestoreGraceActive() {
  return lastSessionRestoreMs != 0 &&
         (millis() - lastSessionRestoreMs < LINK_RESTORE_GRACE_MS);
}

static void declareLinkLost() {
  if (!hasConnectedSession) return;
  if (linkRestoreGraceActive()) return;
  hasConnectedSession = false;
  lastLinkHealthyMs = 0;
  linkTxFailStreak = 0;
  if (nrfSessionKnown && linkedRaceChannel != 0) {
    nrfAutoRelinking = true;
    currentChannel = linkedRaceChannel;
    nrf.setChannel(currentChannel);
    setWritingPipeByIndex(currentPipeIndex);
    nrf.flush_rx();
    if (DEBUG_NRF) Serial.println(F("NRF link lost -> auto relink"));
  } else {
    nrfAutoRelinking = false;
    if (DEBUG_NRF) Serial.println(F("NRF link lost -> druk CONNECT"));
  }
}

static void noteRuntimeTxResult(bool ok) {
  if (ok) {
    linkTxFailStreak = 0;
    markLinkHealthy();
    return;
  }
  if (linkRestoreGraceActive()) return;
  if (linkTxFailStreak < 255) linkTxFailStreak++;
}

void handleNRFCommunication(int speed, bool rearPressed) {
  if (!nrfAvailable) return;
  if (!hasConnectedSession && !nrfAutoRelinking) return;

  if (nrfAutoRelinking && !hasConnectedSession) {
    pollNrfConnectPackets(nullptr, nullptr);
    if (millis() - lastRelinkReqMs >= LINK_RELINK_REQ_MS) {
      sendRelinkReq();
    }
    return;
  }

  uint8_t txSpeed = map(speed, 0, 127, 0, 127); 
  uint8_t dataByte = (txSpeed & 0x7F);
  if (rearPressed) dataByte |= 0x80; 

  if (DEBUG_NRF) {
    static int lastTxSpeed = -1;
    static int lastTxRear = -1;
    int txRear = rearPressed ? 1 : 0;
    bool speedChangedEnough = (lastTxSpeed < 0) || (abs((int)txSpeed - lastTxSpeed) >= inputDeltaSteps);
    if (speedChangedEnough || txRear != lastTxRear) {
      if (DEBUG_NRF) {
        Serial.print(F("TX Speed="));
        Serial.print(txSpeed);
        Serial.print(F(" Rear="));
        Serial.println(txRear);
      }
      lastTxSpeed = txSpeed;
      lastTxRear = txRear;
    }
  }

  nrf.stopListening();
  bool ok = nrf.write(&dataByte, 1);
  nrf.startListening();
  noteRuntimeTxResult(ok);

  if (millis() - lastHeartbeatMs > 250) {
    uint8_t hb[3] = {PKT_HEARTBEAT, (uint8_t)CONTROLLER_ID, 0};
    hb[2] = crc8Simple(hb, 2);
    nrf.stopListening();
    bool hbOk = nrf.write(&hb, 3);
    nrf.startListening();
    if (hbOk) {
      markLinkHealthy();
    }
    lastHeartbeatMs = millis();
  }

  if (!linkRestoreGraceActive() &&
      (linkTxFailStreak >= LINK_TX_FAIL_MAX ||
       (lastLinkHealthyMs != 0 && millis() - lastLinkHealthyMs > LINK_UNHEALTHY_MS))) {
    declareLinkLost();
  }
}

void handleNrfConnect() {
  if (!nrfAvailable) return;

  static uint32_t lastConnectModeStartMs = 0;
  static bool connectChannelLocked = false;
  static uint32_t confirmSentAtMs = 0;
  uint32_t connectRefMs = connectLastActivityMs > connectModeStartMs
                              ? connectLastActivityMs
                              : connectModeStartMs;
  uint32_t discoveryElapsedMs =
      connectModeStartMs > 0 ? (millis() - connectRefMs) : 0;

  if (connectChannelLocked && confirmSentAtMs != 0 &&
      millis() - confirmSentAtMs > LINK_HANDSHAKE_RETRY_MS) {
    connectChannelLocked = false;
    confirmSentAtMs = 0;
    if (DEBUG_NRF) Serial.println(F("NRF handshake retry"));
  }

  if (connectModeStartMs != lastConnectModeStartMs) {
    lastConnectModeStartMs = connectModeStartMs;
    connectChannelLocked = false;
    currentChannel = NRF_PAIR_CHANNEL;
    nrf.setChannel(currentChannel);
    setWritingPipeByIndex(0);
    nrf.flush_rx();
    lastPairReqMs = 0;
    if (DEBUG_NRF) {
      Serial.print(F("NRF pair handshake ch="));
      Serial.print(NRF_PAIR_CHANNEL);
      Serial.print(F(" timeout="));
      Serial.print(CONNECT_DISCOVERY_TIMEOUT_MS / 1000);
      Serial.println(F("s"));
    }
  }

  if (connectModeStartMs > 0 && discoveryElapsedMs >= CONNECT_DISCOVERY_TIMEOUT_MS) {
    currentMode = RIJDEN;
    connectModeStartMs = 0;
    connectLastActivityMs = 0;
    connectChannelLocked = false;
    nrfSessionRelink = false;
    if (nrfSessionKnown && linkedRaceChannel != 0) {
      currentChannel = linkedRaceChannel;
      nrf.setChannel(currentChannel);
      setWritingPipeByIndex(currentPipeIndex);
    } else {
      currentChannel = NRF_DEFAULT_RACE_CHANNEL;
      nrf.setChannel(currentChannel);
      setWritingPipeByIndex(0);
    }
    nrfAutoRelinking = false;
    if (DEBUG_NRF) Serial.println(F("NRF connect timeout -> RIJDEN"));
    return;
  }

  pollConnectHandshake(&connectChannelLocked, &confirmSentAtMs,
                       connectChannelLocked ? 6 : 2);
  if (currentMode != NRF_MODE) return;

  if (connectChannelLocked) return;

  if (millis() - lastPairReqMs > 250) {
    currentChannel = NRF_PAIR_CHANNEL;
    nrf.setChannel(currentChannel);
    setWritingPipeByIndex(0);

    uint8_t req[3] = {PKT_CONNECT_REQ, (uint8_t)CONTROLLER_ID, 0};
    req[2] = crc8Simple(req, 2);
    nrf.stopListening();
    bool reqSent = false;
    for (uint8_t attempt = 0; attempt < 3; attempt++) {
      if (nrf.write(&req, 3)) {
        reqSent = true;
        break;
      }
      delay(2);
    }
    nrf.startListening();
    lastPairReqMs = millis();
    if (DEBUG_NRF) {
      if (DEBUG_NRF) {
        static uint32_t lastReqLogMs = 0;
        if (millis() - lastReqLogMs > 2000) {
          Serial.print(reqSent ? F("NRF CONNECT_REQ tx ok id=") : F("NRF CONNECT_REQ tx FAIL id="));
          Serial.println(CONTROLLER_ID);
          lastReqLogMs = millis();
        }
      }
    }
    pollConnectHandshake(&connectChannelLocked, &confirmSentAtMs, 4);
  }
}

// --- INPUT & CALCULATIONS ---

void readButtons() {
  static unsigned long lastDebounceTop = 0, lastDebounceRear = 0;
  static bool lastRawTop = HIGH, lastRawRear = HIGH;
  bool rTop = digitalRead(pinTopPush);
  bool rRear = digitalRead(pinRearPush);

  if (rTop != lastRawTop) lastDebounceTop = millis();
  if ((millis() - lastDebounceTop) > 50) {
    if (rTop != topButtonState) {
      topButtonState = rTop;
      if (topButtonState == LOW) { topPressed = true; modeTimer = millis(); }
      else topReleased = true;
    }
  }
  lastRawTop = rTop;

  if (rRear != lastRawRear) lastDebounceRear = millis();
  if ((millis() - lastDebounceRear) > 50) {
    if (rRear != rearButtonState) {
      rearButtonState = rRear;
      if (rearButtonState == LOW) { rearPressed = true; }
      else rearReleased = true;
    }
  }
  lastRawRear = rRear;
}

void checkTransitions() {
  /** Rear button released while top is held: rearReleased lasts one frame; latch until long-press timeout. */
  static bool rearTapWhileTopHeld = false;
  /** vMin via rear button: top must be released (modeTimer is only for top; without this path a long rear press did nothing). */
  static unsigned long rearVmHoldStartMs = 0;
  static bool rearVmLongEvaluated = false;

  if (topButtonState == HIGH) {
    if (rearButtonState == LOW) {
      if (rearVmHoldStartMs == 0)
        rearVmHoldStartMs = millis();
      if (!rearVmLongEvaluated && millis() - rearVmHoldStartMs >= LONG_PRESS_MS) {
        rearVmLongEvaluated = true;
        int distAbs = 0;
        if (triggerAtZeroForModes(&distAbs)) {
          // Don't enter VMIN_MODE yet - wait for release!
          modeLock = true;  // Start LED blinking to indicate ready
          if (DEBUG_MODE) {
            Serial.println(F("VMIN ready - release rear to enter mode"));
          }
        }
        if (DEBUG_MODE) {
          int lim = getDeadzoneCounts() + modeSwitchZeroExtra;
          Serial.print(F("VMIN blocked (rear long): |adc-rawMin|="));
          Serial.print(distAbs);
          Serial.print(F(" (lim "));
          Serial.print(lim);
          Serial.println(F(")"));
        }
      }
    } else {
      // Rear button released - check if we should enter VMIN_MODE
      if (rearVmLongEvaluated && modeLock) {
        // Enter VMIN mode now!
        currentMode = VMIN_MODE;
        modeTimer = 0;
        gVMinLastActivityMs = millis();
        if (DEBUG_MODE) {
          Serial.println(F("Mode -> VMIN (rear released)"));
          Serial.println(F("Use trigger for preview, rear press to save"));
        }
      }
      rearVmHoldStartMs = 0;
      rearVmLongEvaluated = false;
    }
  } else {
    rearVmHoldStartMs = 0;
    rearVmLongEvaluated = false;
  }

  if (modeTimer == 0) return;
  uint32_t duration = millis() - modeTimer;

  if (topReleased) {
    rearTapWhileTopHeld = false;
  }
  if (topButtonState == LOW && rearReleased) {
    rearTapWhileTopHeld = true;
  }

  if (topReleased && duration > SHORT_PRESS_MIN_MS && duration < LONG_PRESS_MS) {
    hasConnectedSession = false;
    lastLinkHealthyMs = 0;
    linkTxFailStreak = 0;
    nrfAutoRelinking = false;
    nrfSessionRelink = false;
    currentMode = NRF_MODE;
    connectModeStartMs = millis();
    connectLastActivityMs = connectModeStartMs;
    currentChannel = NRF_PAIR_CHANNEL;
    nrf.setChannel(currentChannel);
    setWritingPipeByIndex(0);
    modeTimer = 0;
    if (DEBUG_MODE) Serial.println(F("Mode -> NRF_CONNECT"));
  } else if (topButtonState == LOW && duration >= LONG_PRESS_MS) {
    if (rearReleased || rearTapWhileTopHeld) {
      rearTapWhileTopHeld = false;
      currentMode = CAL_MODE;
      modeLock = true;
      modeTimer = 0;
      calIgnoreFirstRearRelease = false;
      calCaptureNeedsReset = true;
      if (DEBUG_MODE) Serial.println(F("Mode -> CAL"));
    } else if (rearButtonState == LOW) {
      /** Top + rear held together: no rear-release edge, so the previous logic did nothing. */
      rearTapWhileTopHeld = false;
      currentMode = CAL_MODE;
      modeLock = true;
      modeTimer = 0;
      calIgnoreFirstRearRelease = true;
      calCaptureNeedsReset = true;
      if (DEBUG_MODE) Serial.println(F("Mode -> CAL (both)"));
    }
    /** vMin only via a long rear press (top released); avoid top-long+rear-held mode/NRF ambiguity. */
  }
  /** Long top press without CAL (for example, rear released): release top to clear modeTimer. */
  if (topReleased && duration >= LONG_PRESS_MS)
    modeTimer = 0;
}

/**
 * Check if trigger is in bottom deadzone (around rest position)
 */
bool triggerInBottomDeadzone(int adc) {
  int range = abs(rawMax - rawMin);
  if (range <= 0) return true;  // No range = always in deadzone
  
  int deadzoneCounts = (int)((float)range * deadZoneZero / 100.0f + 0.5f);
  
  if (rawMin < rawMax) {
    // Normal direction: zero is low value
    int zeroDeadzone = rawMin + deadzoneCounts;
    return (adc <= zeroDeadzone);
  } else {
    // Reversed direction: zero is high value  
    int zeroDeadzone = rawMin - deadzoneCounts;
    return (adc >= zeroDeadzone);
  }
}

/**
 * Check if trigger is in top deadzone (around max position) 
 */
bool triggerInTopDeadzone(int adc) {
  int range = abs(rawMax - rawMin);
  if (range <= 0) return true;  // No range = always in deadzone
  
  int deadzoneCounts = (int)((float)range * deadZoneMax / 100.0f + 0.5f);
  
  if (rawMin < rawMax) {
    // Normal direction: max is high value
    int maxDeadzone = rawMax - deadzoneCounts;
    return (adc >= maxDeadzone);
  } else {
    // Reversed direction: max is low value
    int maxDeadzone = rawMax + deadzoneCounts;
    return (adc <= maxDeadzone);
  }
}

/** ADC-travel 0…1: rawMin = rest, rawMax = full gas; may be rawMax < rawMin (reversed hall signal). */
float normalizedHallTravel01(int adc) {
  int span = abs(rawMax - rawMin);
  if (span <= 0) return 0.0f;
  
  // Apply deadzones: bottom = 0, top = 1
  if (triggerInBottomDeadzone(adc)) return 0.0f;
  if (triggerInTopDeadzone(adc)) return 1.0f;
  
  float t;
  if (rawMax >= rawMin)
    t = (float)(adc - rawMin) / (float)span;
  else
    t = (float)(rawMin - adc) / (float)span;
  
  // Constrain to 0-1 range
  if (t < 0.0f) t = 0.0f;
  else if (t > 1.0f) t = 1.0f;
  return t;
}

#if TRIGGER_USE_DEGREE_ADC_LUT
/** ADC at a mechanical angle (interpolated between knots in triggerDegreeAdc[]). */
static int triggerAdcAtDegree(float deg) {
  const int n = TRIGGER_DEGREE_KNOTS;
  if (n <= 1) return triggerDegreeAdc[0];
  deg = constrain(deg, 0.0f, (float)triggerTraverse);
  float idxF = deg / (float)TRIGGER_DEGREE_STEP_DEG;
  int i0 = (int)idxF;
  if (i0 >= n - 1) return triggerDegreeAdc[n - 1];
  float f = idxF - (float)i0;
  float adcF = (1.0f - f) * (float)triggerDegreeAdc[i0] + f * (float)triggerDegreeAdc[i0 + 1];
  return (int)(adcF + 0.5f);
}

/** ADC → mechanical angle (°), orientation-independent. */
static float triggerDegreeFromAdc(int adc) {
  const int n = TRIGGER_DEGREE_KNOTS;
  if (n <= 1) return 0.0f;

  int ac = adc;
  for (int i = 0; i < n - 1; i++) {
    int a = triggerDegreeAdc[i];
    int b = triggerDegreeAdc[i + 1];
    int lo = min(a, b);
    int hi = max(a, b);
    if (ac < lo || ac > hi) continue;
    float frac = (b == a) ? 0.0f : (float)(ac - a) / (float)(b - a);
    return (float)(i * TRIGGER_DEGREE_STEP_DEG) + frac * (float)TRIGGER_DEGREE_STEP_DEG;
  }

  int adc0 = triggerDegreeAdc[0];
  int adcN = triggerDegreeAdc[n - 1];
  int loAll = min(adc0, adcN);
  int hiAll = max(adc0, adcN);
  if (ac <= loAll) return (adc0 <= adcN) ? 0.0f : (float)triggerTraverse;
  if (ac >= hiAll) return (adc0 <= adcN) ? (float)triggerTraverse : 0.0f;
  return 0.0f;
}

/** Travel 0…1: only between triggerGasStartDeg and triggerGasEndDeg (full stroke = active zone). */
static float mechanicalTravel01FromDegreeAdc(int adc) {
  float deg = triggerDegreeFromAdc(adc);
  float span = (float)(triggerGasEndDeg - triggerGasStartDeg);
  if (span <= 0.0f) return (deg >= (float)triggerGasEndDeg) ? 1.0f : 0.0f;
  return constrain((deg - (float)triggerGasStartDeg) / span, 0.0f, 1.0f);
}
#endif

#if TRIGGER_USE_DEGREE_RIAA_EQUALIZE && !TRIGGER_USE_DEGREE_ADC_LUT
/** Legacy RIAA equalisation (single magnet, 45°); only without the degree LUT. */
static float equalizeTriggerTravel01(float tIn) {
  tIn = constrain(tIn, 0.0f, 1.0f);
  static const int N = 9;
  static const float x[N] = {
      0.000000f, 5.0f / 235.0f, 9.0f / 235.0f, 15.0f / 235.0f, 30.0f / 235.0f,
      56.0f / 235.0f, 115.0f / 235.0f, 209.0f / 235.0f, 235.0f / 235.0f};
  static const float y[N] = {
      0.000000f, 0.000000f, 5.0f / 35.0f, 10.0f / 35.0f, 15.0f / 35.0f,
      20.0f / 35.0f, 25.0f / 35.0f, 30.0f / 35.0f, 35.0f / 35.0f};
  for (int i = 0; i < N - 1; i++) {
    float x0 = x[i];
    float x1 = x[i + 1];
    if (tIn >= x0 && tIn <= x1) {
      float s = (x1 <= x0) ? 0.0f : (tIn - x0) / (x1 - x0);
      s = s * s * (3.0f - 2.0f * s);
      return y[i] + (y[i + 1] - y[i]) * s;
    }
  }
  return y[N - 1];
}
#endif

/** Full trigger travel 0..1 for throttle. Normalize ADC via rawMin/rawMax. */
static float triggerTravel01Full(int adc) {
  return normalizedHallTravel01(adc);
}

void rebuildCalArrayLinear() {
  const int n = TRIGGER_DEGREE_KNOTS;
  if (n <= 1) {
    calArray[0] = rawMin;
    return;
  }
  for (int i = 0; i < n; i++) {
    float t = (float)i / (float)(n - 1);
    calArray[i] = rawMin + (int)((float)(rawMax - rawMin) * t + 0.5f);
  }
}

#if TRIGGER_USE_RELATIVE_10KNOT_CURVE
#if TRIGGER_USE_DEGREE_ADC_LUT
/** Normalise reference ADC to travel 0…1 (rest to peak); independent of the EEPROM span. */
static float normalizedTravel01FromDegreeRef(int adcRef) {
  const int n = TRIGGER_DEGREE_KNOTS;
  int rest = triggerDegreeAdc[0];
  int peak = rest;
  for (int i = 0; i < n; i++) {
    if (triggerDegreeAdc[i] > peak) peak = triggerDegreeAdc[i];
  }
  long refSpan = (long)peak - (long)rest;
  if (refSpan <= 0) return 0.0f;
  float t = (float)((long)adcRef - (long)rest) / (float)refSpan;
  if (t < 0.0f) t = 0.0f;
  else if (t > 1.0f) t = 1.0f;
  return t;
}

/** Monotonically increasing curve shape 0…1 from the reference table (peak plateau is clipped). */
static void buildMonotonicDegreeShape(float* out, int n) {
  float prev = 0.0f;
  for (int i = 0; i < n; i++) {
    float t = normalizedTravel01FromDegreeRef(triggerDegreeAdc[i]);
    if (t < prev) t = prev;
    out[i] = t;
    prev = t;
  }
}

/** calArray: monotonic from rawMin (rest) to rawMax (throttle); gain from the EEPROM span. */
void rebuildCalArrayFromDegreeTable() {
  const int n = TRIGGER_DEGREE_KNOTS;
  if (n <= 1) {
    calArray[0] = rawMin;
    return;
  }
  if (rawMin == rawMax) {
    calArray[0] = rawMin;
    return;
  }

  float shape[TRIGGER_CAL_ARRAY_MAX];
  buildMonotonicDegreeShape(shape, n);
  for (int i = 0; i < n; i++) {
    calArray[i] = rawMin + (int)((float)(rawMax - rawMin) * shape[i] + 0.5f);
  }
}
#endif

#if !TRIGGER_USE_DEGREE_ADC_LUT
/**
 * 10 calibration steps (0°…45°, 5°): Raw from measurement → u = (Raw−RefGas)/(RefRest−RefGas) in 0…1 (100% rest…0% full).
 * Scales to EEPROM rawMin…rawMax. Optional `TRIGGER_REL_PRESS_EXP`: u_w = 1 − pow(1−u, exp)
 * gives more “travel” at the start of the press (stronger when exp < 1).
 */
void rebuildCalArrayFromRelative10KnotTemplate() {
  // Build the calArray shape as the inverse of (travel01 -> relative rest depth u),
  // with knots defined in the table: (IN, Raw) converted to (travel01, u).
  //
  // This keeps the curve independent of absolute rawMin/rawMax:
  // - u=1 always represents 100% rest (rawMin)
  // - u=0 always represents 0% rest / full throttle (rawMax)
  static const int kRefRust = 421;
  static const int kRefGas = 186;
  static const int kRawK[10] = { 421, 421, 416, 412, 406, 391, 365, 306, 212, 186 };
  // IN knots from the table (0..126). travel01 ~ IN/127.
  static const int kINk[10] = { 0, 0, 0, 0, 5, 13, 25, 59, 111, 126 };

  const float spanRef = (float)(kRefRust - kRefGas);
  const int loBound = min(rawMin, rawMax);
  const int hiBound = max(rawMin, rawMax);

  if (spanRef <= 1.0f) {
    rebuildCalArrayLinear();
    return;
  }

  // Precompute (t,u) knots in travel01 space.
  float tK[10];
  float uK[10];
  for (int i = 0; i < 10; i++) {
    tK[i] = (float)kINk[i] / 127.0f;
    float u = ((float)kRawK[i] - (float)kRefGas) / spanRef;
    if (u < 0.f) u = 0.f;
    if (u > 1.f) u = 1.f;
    uK[i] = u;
  }

  // CalArray index i corresponds to travel01 = i/9.
  for (int i = 0; i < 10; i++) {
    float t = (float)i / 9.0f;
    float u;

    if (t <= tK[0]) {
      u = uK[0];
    } else if (t >= tK[9]) {
      u = uK[9];
    } else {
      // Find the segment where t lies between tK[j] and tK[j+1].
      u = uK[9]; // fallback
      for (int j = 0; j < 9; j++) {
        float t0 = tK[j];
        float t1 = tK[j + 1];
        if (t1 <= t0) continue; // Skip duplicates (for example IN=0)
        if (t >= t0 && t <= t1) {
          float f = (t - t0) / (t1 - t0);
          u = uK[j] + f * (uK[j + 1] - uK[j]);
          break;
        }
      }
    }

    // Map u (rest depth) to the current ADC: u=1 -> rawMin, u=0 -> rawMax.
    float adcF = (u * (float)rawMin) + ((1.0f - u) * (float)rawMax);
    calArray[i] = constrain((int)(adcF + 0.5f), loBound, hiBound);
  }
}
#endif  // !TRIGGER_USE_DEGREE_ADC_LUT
#endif  // TRIGGER_USE_RELATIVE_10KNOT_CURVE

static void rebuildTriggerCalArrays() {
  // Currently empty since calibration curves are removed
}

/**
 * Hall sensor curve mapping: convert Hall percentage (0.0-1.0) to speed step (0-15)
 * based on curves potentiometer position (curveStep 0-8 = column 2-10 in lookup table)
 * Curve 4 (centre) = linear, 0-3 = exponential, 5-8 = logarithmic
 */
int hallToSpeedStepCurve(float hall_percentage, int curves_setting) {
  // Constrain input
  if (hall_percentage < 0.0) hall_percentage = 0.0;
  if (hall_percentage > 1.0) hall_percentage = 1.0;
  
  // Map curve setting 0-8 to table columns 2-10 (skip column 1)
  int col = constrain(curves_setting + 2, 2, 10);
  
  // Find the speed step that best matches hall_percentage
  for (int step = 0; step <= 15; step++) {
    if (hall_percentage <= HALL_CURVE_TABLE[step][col]) {
      if (step == 0) return 0;  // Exact 0% = speedstep 0
      
      // Linear interpolation between step-1 and step for greater precision
      float prev_val = HALL_CURVE_TABLE[step-1][col];
      float curr_val = HALL_CURVE_TABLE[step][col];
      
      if (hall_percentage >= prev_val && curr_val > prev_val) {
        float ratio = (hall_percentage - prev_val) / (curr_val - prev_val);
        int interpolated = step - 1 + (int)(ratio + 0.5);
        return constrain(interpolated, 0, 15);
      }
      return step - 1;
    }
  }
  
  return 15; // Maximum speed step
}

/** Max. coast time (ms) for IN 127→0; step 6 = 1/5 … step 10 = `coastDelayMaxMs`. */
static unsigned long coastMaxMsForBrakeStep(int step) {
  step = constrain(step, 6, 10);
  return coastDelayMaxMs * (unsigned long)(step - 5) / 5u;
}

/** Brake pump pattern length: position 0 = long (gentle), position 4 = short (aggressive). */
static uint8_t brakePumpPatternLen(int bs) {
  static const uint8_t kLen[5] = { 6, 5, 4, 3, 2 };  // Position 0=longest cycle, 4=shortest
  return kLen[constrain(bs, 0, 4)];
}

/** Brake pump: position 0 = min intensity/duty, position 4 = max intensity/duty. */
static uint8_t brakePumpPatternAt(int bs, uint8_t patIdx) {
  bs = constrain(bs, 0, 4);
  
  // Different intensities per brake setting for a stronger effect
  static const uint8_t kIntensity[5] = { 12, 18, 25, 32, 40 };  // Position 0=weakest, 4=strongest
  static const uint8_t kOnCount[5] = { 1, 2, 2, 2, 3 };        // Duty cycle differences
  
  uint8_t len = brakePumpPatternLen(bs);
  patIdx = (uint8_t)(patIdx % len);
  uint8_t hi = kIntensity[bs];  // Different intensity per setting
  uint8_t lo = (uint8_t)constrain(BRAKE_PUMP_OFF_TX, 0, 127);
  uint8_t onCount = kOnCount[bs];
  if (onCount > len) onCount = len;
  return (patIdx < onCount) ? hi : lo;
}

/**
 * Simple vMin implementation: always use max of curve and vMin
 * No state needed - just compare every time
 */
static int applyVMinToSpeedStep(int curveSpeedStep) {
  return max(curveSpeedStep, vMinSpeedStep);
}

/**
 * True als trigger effectief op rawMin. Gemiddelde over meerdere samples tegen ruis;
 * limiet = getDeadzoneCounts() + modeSwitchZeroExtra (rij-deadzone blijft getDeadzoneCounts()).
 */
bool triggerAtZeroForModes(int* outDistAbs) {
  const uint8_t n = 8;
  long sum = 0;
  for (uint8_t i = 0; i < n; i++) sum += readAnalogStable(pinTrigger);
  int adc = (int)((sum + n / 2) / (long)n);
  int d = abs(adc - rawMin);
  if (outDistAbs) *outDistAbs = d;
  return d <= (getDeadzoneCounts() + modeSwitchZeroExtra);
}



int calculateDrivingSpeed(int adcHall, bool triggerActive) {
  // === SINGLE CENTRAL SPEED CALCULATION ===
  static unsigned long speedKickStartedMs = 0;
  static bool speedKickArmed = true;
  static bool speedKickActive = false;
  
  // 1. BASIC SPEED: Trigger + Curves → speedstep 0-15
  float hallPct = triggerTravel01Full(adcHall);
  int curveSpeedStep = hallToSpeedStepCurve(hallPct, curveStep);
  
  // vMin: simple floor value when trigger active (skip in vMin calibration mode)
  bool triggerInBottomZone = triggerInBottomDeadzone(adcHall);
  
  int speedStepWithVMin;
  if (triggerInBottomZone) {
    speedStepWithVMin = 0;  // Trigger in deadzone = always 0
  } else if (currentMode == VMIN_MODE) {
    speedStepWithVMin = curveSpeedStep;  // In vMin mode: use raw curve speedstep for preview
  } else {
    speedStepWithVMin = applyVMinToSpeedStep(curveSpeedStep);  // Normal mode: apply vMin floor
  }
  
  int basicSpeed = (int)(127.0f * (float)speedStepWithVMin / 15.0f + 0.5f);
  basicSpeed = constrain(basicSpeed, 0, 127);
  
  // 2. COAST EFFECT: Ramp down over time when trigger released
  basicSpeed = applyCoastEffect(basicSpeed, adcHall);
  
  // 3. BRAKE EFFECT: Pulse pattern when brake active  
  basicSpeed = applyBrakeEffect(basicSpeed, adcHall);

  // Apply the departure kick once, after the trigger has returned to zero.
  if (triggerInBottomZone) {
    speedKickArmed = true;
    speedKickActive = false;
    speedKickStartedMs = 0;
  } else if (currentMode == RIJDEN && triggerActive && speedKickArmed &&
             speedStepWithVMin > 0) {
    speedKickStartedMs = millis();
    speedKickArmed = false;
    speedKickActive = true;
  }

  if (speedKickActive && millis() - speedKickStartedMs >= vKickDuration) {
    speedKickActive = false;
  }
  if (currentMode == RIJDEN && triggerActive && speedKickActive) {
    basicSpeed = constrain(basicSpeed + vKickValue, 0, 127);
  }
  
  return basicSpeed;
}

// Helper function: Apply coast ramping effect
int applyCoastEffect(int speed, int adcHall) {
  static unsigned long s_coastAnchorMs = 0;
  static int s_coastStartTx = 0;
  static bool s_coastAnchorValid = false;
  static int s_prevOut = 0;
  
  bool triggerInBottomZone = triggerInBottomDeadzone(adcHall);
  int bs = constrain(brakeStep, 0, POT_STEP_MAX_INDEX);
  bool coastPot = (bs >= 6);
  
  // Coast activation: trigger released AND coast potmeter AND had previous speed
  bool coastActive = triggerInBottomZone && coastPot && s_prevOut > 0;
  
  if (coastActive && !s_coastAnchorValid) {
    // Start coast: anchor time and start speed
    s_coastAnchorMs = millis();
    s_coastStartTx = s_prevOut;
    s_coastAnchorValid = true;
  } else if (!coastActive) {
    // Reset coast when not active
    s_coastAnchorValid = false;
  }
  
  // Apply coast ramp if active
  if (s_coastAnchorValid && coastActive) {
    float coastTime = coastMaxMsForBrakeStep(bs);
    unsigned long elapsedMs = millis() - s_coastAnchorMs;
    float progress = (float)elapsedMs / coastTime;
    
    if (progress >= 1.0f) {
      speed = 0;  // Coast finished
      s_coastAnchorValid = false;
    } else {
      // Ramp from start to 0
      speed = s_coastStartTx - (int)((float)s_coastStartTx * progress + 0.5f);
      speed = constrain(speed, 0, 127);
    }
  }
  
  s_prevOut = speed;
  return speed;
}

// Helper function: Apply brake pump effect  
int applyBrakeEffect(int speed, int adcHall) {
  static bool s_brakePumpHold = false;
  static unsigned long s_brakeHoldArmMs = 0;
  static bool s_brakePumpSessionArmed = true;
  static uint8_t s_brakePumpPatIdx = 0;
  static unsigned long s_brakePumpLastCycleMs = 0;
  static int s_prevOut = 0;
  
  bool triggerInBottomZone = triggerInBottomDeadzone(adcHall);
  int bs = constrain(brakeStep, 0, POT_STEP_MAX_INDEX);
  bool brakePot = (bs <= BRAKE_PUMP_STEP_MAX_INDEX);  // 0-4
  
  // Brake pump activation: trigger released AND brake potmeter AND had previous speed
  bool brakeActive = triggerInBottomZone && brakePot && s_prevOut > 0;
  
  if (brakeActive && s_brakePumpSessionArmed && !s_brakePumpHold) {
    // Start brake pump session
    s_brakePumpHold = true;
    s_brakeHoldArmMs = millis();
    s_brakePumpPatIdx = 0;
    s_brakePumpLastCycleMs = millis();
  }
  
  // Apply brake pump pattern if active
  if (s_brakePumpHold) {
    // Check timeout
    if ((millis() - s_brakeHoldArmMs) >= brakeDelay) {
      s_brakePumpHold = false;
      s_brakePumpSessionArmed = false;
      speed = 0;  // End with 0
    } else {
      // Apply pump pattern
      if (millis() - s_brakePumpLastCycleMs >= BRAKE_PUMP_CYCLE_MS) {
        uint8_t plen = brakePumpPatternLen(bs);
        s_brakePumpPatIdx = (uint8_t)((s_brakePumpPatIdx + 1) % plen);
        s_brakePumpLastCycleMs = millis();
      }
      speed = (int)brakePumpPatternAt(bs, s_brakePumpPatIdx);
    }
  }
  
  // Reset session when trigger active
  if (!triggerInBottomZone) {
    s_brakePumpHold = false;
    s_brakePumpSessionArmed = true;
  }
  
  s_prevOut = speed;
  return speed;
}

void regenerateControllerId() {
  randomSeed(analogRead(pinNoiseSeed) ^ millis());
  CONTROLLER_ID = random(1, 254);
  EEPROM.update(EEPROM_ID_ADDR, CONTROLLER_ID);
}

void generateNrfID() {
  CONTROLLER_ID = EEPROM.read(EEPROM_ID_ADDR);
  if (CONTROLLER_ID == 0 || CONTROLLER_ID == 255) {
    regenerateControllerId();
  }
}

#if CALIB_SERVO_TRIGER
static int readServoCalibrationHall() {
  const uint8_t sampleCount = 8;
  long sum = 0;
  for (uint8_t i = 0; i < sampleCount; i++) {
    sum += readAnalogStable(pinTrigger);
  }
  return (int)((sum + sampleCount / 2) / sampleCount);
}

static void clearServoOneShotTimeout() {
  servoOneShotTimeoutActive = false;
  servoOneShotTimeoutMs = 0;
}

static void scheduleServoOneShotTimeout() {
  servoOneShotTimeoutActive = true;
  servoOneShotTimeoutMs = millis() + servoSignalCutOff;
}

static void updateServoOneShotTimeout() {
  if (!servoOneShotTimeoutActive) return;
  if (millis() < servoOneShotTimeoutMs) return;

  if (servoCalibration.attached()) {
    servoCalibration.detach();
  }
  clearServoOneShotTimeout();
}

static void servoCalibrationMoveTo(int relativeAngle) {
  relativeAngle = constrain(relativeAngle, 0, servoCalibrationMaxAngle);
  servoCalibrationAngle = relativeAngle;
  servoCalibration.write(SERVO_CALIBRATION_CENTRE_DEG + relativeAngle);
  servoCalibrationWaitStartedMs = millis();
  servoCalibrationPhase = SERVO_CAL_WAITING;
}

static void stopServoCalibration(bool report) {
  clearServoOneShotTimeout();
  if (servoCalibration.attached()) {
    servoCalibration.detach();
  }
  servoCalibrationPhase = SERVO_CAL_IDLE;
  if (currentMode == SERVO_CAL_MODE) currentMode = RIJDEN;
  if (report) Serial.println(F("SERVO TRIGGER CALIBRATION STOPPED"));
}

static void startServoCalibration() {
  if (servoCalibrationPhase != SERVO_CAL_IDLE) {
    Serial.println(F("SERVO TRIGGER CALIBRATION ALREADY ACTIVE"));
    return;
  }

  clearServoOneShotTimeout();
  servoCalibration.attach(pinServoCalibration);
  servoCalibrationHallMin = 1023;
  servoCalibrationHallMax = 0;
  servoCalibrationHallMinAngle = 0;
  servoCalibrationHallMaxAngle = 0;
  servoCalibrationShakeMoves = 0;
  servoCalibrationShaking = true;
  servoCalibrationRestHall = readServoCalibrationHall();
  servoCalibration.write(SERVO_CALIBRATION_CENTRE_DEG);
  servoCalibrationAngle = 0;
  currentMode = SERVO_CAL_MODE;
  Serial.println(F("SERVO TRIGGER CALIBRATION STARTED"));
  Serial.print(F("rawHall = "));
  Serial.print(servoCalibrationRestHall);
  Serial.print(F(", angle = "));
  Serial.print(servoCalibrationMaxAngle);
  Serial.print(F(", steps = "));
  Serial.println(servoCalibrationMaxAngle / SERVO_CALIBRATION_STEP_DEG);
  Serial.println(F("SHAKE max <-> max-4 (3x)"));
  servoCalibrationMoveTo(servoCalibrationMaxAngle);
}

static bool parseServoCalibrationSet(const char* command, int* value, bool* relative) {
  if (strncmp(command, "SET ", 4) != 0) return false;

  const char* p = command + 4;
  if (*p == '\0') return false;
  *relative = (*p == '+' || *p == '-');
  bool negative = *p == '-';
  if (*relative) p++;
  if (*p < '0' || *p > '9') return false;

  int parsed = 0;
  while (*p >= '0' && *p <= '9') {
    parsed = parsed * 10 + (*p - '0');
    if (parsed > 1000) return false;
    p++;
  }
  if (*p != '\0') return false;
  *value = negative ? -parsed : parsed;
  return true;
}

static void handleServoCalibrationCommand(const char* command) {
  if (strcmp(command, "CALCURVE = ON") == 0 ||
      strcmp(command, "CALCURVE=ON") == 0) {
    USE_CAL_CURVE = true;
    saveCalCurveSetting(true);
    rebuildTriggerCalArrays();
    Serial.println(F("CALCURVE ON"));
    return;
  }
  if (strcmp(command, "CALCURVE = OFF") == 0 ||
      strcmp(command, "CALCURVE=OFF") == 0) {
    USE_CAL_CURVE = false;
    saveCalCurveSetting(false);
    Serial.println(F("CALCURVE OFF"));
    return;
  }
  if (strcmp(command, "CALSTART") == 0) {
    startServoCalibration();
    return;
  }
  if (strcmp(command, "CALSTOP") == 0) {
    stopServoCalibration(true);
    return;
  }
  if (strcmp(command, "CENTRE") == 0 || strcmp(command, "CENTER") == 0) {
    if (servoCalibrationPhase != SERVO_CAL_IDLE) stopServoCalibration(true);
    servoCalibration.attach(pinServoCalibration);
    servoCalibration.write(SERVO_CALIBRATION_CENTRE_DEG);
    scheduleServoOneShotTimeout();
    Serial.println(F("SERVO CENTRE"));
    return;
  }

  int value = 0;
  bool relative = false;
  if (parseServoCalibrationSet(command, &value, &relative)) {
    if (servoCalibrationPhase != SERVO_CAL_IDLE) {
      Serial.println(F("SET BLOCKED DURING CALIBRATION"));
      return;
    }
    servoCalibrationMaxAngle = relative
        ? constrain(servoCalibrationMaxAngle + value, 0, 90)
        : constrain(value, 0, 90);
    scheduleServoOneShotTimeout();
    Serial.print(F("SERVO MAX ANGLE = "));
    Serial.println(servoCalibrationMaxAngle);
    return;
  }

  Serial.println(F("SERVO COMMAND ERROR"));
}

void handleServoCalibrationSerial() {
  while (Serial.available() > 0) {
    char received = (char)Serial.read();
    if (received == '\r' || received == '\n') {
      if (servoCalibrationCommandLength > 0) {
        servoCalibrationCommand[servoCalibrationCommandLength] = '\0';
        for (uint8_t i = 0; i < servoCalibrationCommandLength; i++) {
          if (servoCalibrationCommand[i] >= 'a' && servoCalibrationCommand[i] <= 'z') {
            servoCalibrationCommand[i] -= 'a' - 'A';
          }
        }
        handleServoCalibrationCommand(servoCalibrationCommand);
        servoCalibrationCommandLength = 0;
      }
      continue;
    }
    if (servoCalibrationCommandLength < sizeof(servoCalibrationCommand) - 1) {
      servoCalibrationCommand[servoCalibrationCommandLength++] = received;
    } else {
      servoCalibrationCommandLength = 0;
      Serial.println(F("SERVO COMMAND TOO LONG"));
    }
  }
}

void handleServoCalibrationMode() {
  if (rearButtonState == LOW) {
    stopServoCalibration(true);
    return;
  }
  if (servoCalibrationPhase != SERVO_CAL_WAITING) return;
  if (millis() - servoCalibrationWaitStartedMs < 1000) return;

  int hall = readServoCalibrationHall();
  Serial.print(servoCalibrationAngle);
  Serial.print(F(", "));
  Serial.println(hall);

  if (servoCalibrationShaking) {
    if ((servoCalibrationShakeMoves & 1) == 0) {
      if (hall < servoCalibrationHallMin) {
        servoCalibrationHallMin = hall;
        servoCalibrationHallMinAngle = servoCalibrationAngle;
      }
      if (hall > servoCalibrationHallMax) {
        servoCalibrationHallMax = hall;
        servoCalibrationHallMaxAngle = servoCalibrationAngle;
      }

      if (servoCalibrationShakeMoves >= 6) {
        servoCalibrationShaking = false;
        servoCalibrationMoveTo(max(servoCalibrationMaxAngle - SERVO_CALIBRATION_STEP_DEG,
                                   0));
      } else {
        servoCalibrationMoveTo(max(servoCalibrationMaxAngle -
                                   SERVO_CALIBRATION_SHAKE_DELTA_DEG, 0));
        servoCalibrationShakeMoves++;
      }
    } else {
      servoCalibrationMoveTo(servoCalibrationMaxAngle);
      servoCalibrationShakeMoves++;
    }
    return;
  }

  if (hall < servoCalibrationHallMin) {
    servoCalibrationHallMin = hall;
    servoCalibrationHallMinAngle = servoCalibrationAngle;
  }
  if (hall > servoCalibrationHallMax) {
    servoCalibrationHallMax = hall;
    servoCalibrationHallMaxAngle = servoCalibrationAngle;
  }

  if (servoCalibrationAngle <= 0) {
    rawMin = servoCalibrationHallMin;
    rawMax = servoCalibrationHallMax;
    rebuildTriggerCalArrays();
    servoCalibrationPhase = SERVO_CAL_IDLE;
    currentMode = RIJDEN;
    Serial.print(F("SERVO TRIGGER CALIBRATION FINISHED rawMin="));
    Serial.print(rawMin);
    Serial.print(F(" @ angle="));
    Serial.print(servoCalibrationHallMinAngle);
    Serial.print(F(" | rawMax="));
    Serial.print(rawMax);
    Serial.print(F(" @ angle="));
    Serial.println(servoCalibrationHallMaxAngle);
    return;
  }
  servoCalibrationMoveTo(max(servoCalibrationAngle - SERVO_CALIBRATION_STEP_DEG, 0));
}
#endif

void handleCalibrationMode() {
  static int cMin = 1023, cMax = 0;
  static int lastCalLog = -1;

  if (calCaptureNeedsReset) {
    calCaptureNeedsReset = false;
    cMin = 1023;
    cMax = 0;
    lastCalLog = -1;
  }

  int v = analogRead(pinTrigger);
  if (v < cMin) cMin = v;
  if (v > cMax) cMax = v;

  if (DEBUG_MODE && DEBUG_HALL) {
    static int lastHallDbg = -1;
    if (lastHallDbg < 0 || abs(v - lastHallDbg) >= MIN_HALL_CHANGE) {
      Serial.print(F("HALL "));
      Serial.println(v);
      lastHallDbg = v;
    }
  }

  if (DEBUG_MODE && DEBUG_TRIGGER &&
      (lastCalLog < 0 || abs(v - lastCalLog) >= inputDeltaSteps)) {
    Serial.print(F("CAL Raw="));
    Serial.print(v);
    Serial.print(F(" Min="));
    Serial.print(cMin);
    Serial.print(F(" Max="));
    Serial.println(cMax);
    lastCalLog = v;
  }

  if (rearReleased) {
    if (calIgnoreFirstRearRelease) {
      calIgnoreFirstRearRelease = false;
      return;
    }

    int restAdc = v;
    int lo = min(cMin, cMax);
    int hi = max(cMin, cMax);
    int spanUp = hi - restAdc;
    int spanDown = restAdc - lo;
    int gasAdc;
    if (spanUp >= spanDown && spanUp >= TRIGGER_CAL_MIN_SPAN)
      gasAdc = hi;
    else if (spanDown >= TRIGGER_CAL_MIN_SPAN)
      gasAdc = lo;
    else if (spanUp >= spanDown)
      gasAdc = hi;
    else
      gasAdc = lo;
    int span = abs(gasAdc - restAdc);

    if (span < TRIGGER_CAL_MIN_SPAN) {
      if (DEBUG_MODE && DEBUG_TRIGGER) {
        Serial.print(F("[CAL] Save blocked: span too small ("));
        Serial.print(span);
        Serial.print(F(" rest="));
        Serial.print(restAdc);
        Serial.print(F(" lo="));
        Serial.print(lo);
        Serial.print(F(" hi="));
        Serial.println(hi);
        Serial.println(F("[CAL] Sweep to full throttle from rest, then press rear again."));
      }
      for (int i = 0; i < 4; i++) {
        statusLedsMirror(HIGH);
        delay(60);
        statusLedsMirror(LOW);
        delay(60);
      }
      return;
    }

    rawMin = restAdc;
    rawMax = gasAdc;
    EEPROM.put(0, rawMin);
    EEPROM.put(sizeof(int), rawMax);
    EEPROM.update(EEPROM_CHECK_ADDR, MAGIC_BYTE);
    rebuildTriggerCalArrays();
    if (DEBUG_MODE && DEBUG_TRIGGER) {
      Serial.print(F("[CAL] Saved rest="));
      Serial.print(rawMin);
      Serial.print(F(" gas="));
      Serial.print(rawMax);
      Serial.print(F(" span="));
      Serial.println(span);
    }
    lastCalLog = -1;
    cMin = 1023;
    cMax = 0;
    calIgnoreFirstRearRelease = false;
    modeTimer = 0;
    modeLock = false;
    topPressed = topReleased = rearPressed = rearReleased = false;
    currentMode = RIJDEN;
  }
}

void handlePotCalibrationMode() {
  static int bMin = 1023, bMax = 0, cMin = 1023, cMax = 0;
  static bool started = false;
  static int lastB = -1, lastC = -1;
  static unsigned long lastActivityMs = 0;

  int b = readAnalogStable(pinBrake);
  int c = readAnalogStable(pinCurve);

  if (!started) {
    started = true;
    bMin = bMax = b;
    cMin = cMax = c;
    if (DEBUG_MODE) {
      Serial.println(F("[POT] START capture"));
      Serial.println(F("[POT] Move both pots over full range now."));
    }
    lastActivityMs = millis();
  }

  if (b < bMin) bMin = b;
  if (b > bMax) bMax = b;
  if (c < cMin) cMin = c;
  if (c > cMax) cMax = c;
  if (abs(b - lastB) >= inputDeltaSteps || abs(c - lastC) >= inputDeltaSteps || rearPressed || rearReleased) {
    lastActivityMs = millis();
  }

  if (millis() - lastActivityMs > IDLE_TIMEOUT_MS) {
    // Timeout/abort without saving: two long flashes, then return to driving.
    blinkBothLeds(2, 250, 180);
    started = false;
    potCalIgnoreFirstRearRelease = false;
    currentMode = RIJDEN;
    if (DEBUG_MODE) Serial.println(F("[POT] Timeout -> exit without save"));
    return;
  }

  if (DEBUG_MODE &&
      ((lastB < 0) || abs(b - lastB) >= inputDeltaSteps ||
       (lastC < 0) || abs(c - lastC) >= inputDeltaSteps)) {
    Serial.print(F("[POT] B raw/min/max "));
    Serial.print(b);
    Serial.print(F(" "));
    Serial.print(bMin);
    Serial.print(F("/"));
    Serial.print(bMax);
    Serial.print(F(" | C raw/min/max "));
    Serial.print(c);
    Serial.print(F(" "));
    Serial.print(cMin);
    Serial.print(F("/"));
    Serial.println(cMax);
    lastB = b;
    lastC = c;
  }

  if (rearReleased) {
    if (potCalIgnoreFirstRearRelease) {
      potCalIgnoreFirstRearRelease = false;
      // Safety release accepted: one short pulse.
      blinkBothLeds(1, 120, 80);
      if (DEBUG_MODE) {
        Serial.println(F("[POT] Safety release ignored."));
        Serial.println(F("[POT] Press+release rear now to SAVE."));
      }
      return;
    }

    if ((bMax - bMin) < 40 || (cMax - cMin) < 40) {
      if (DEBUG_MODE) {
        Serial.println(F("[POT] SAVE BLOCKED: range too small."));
        Serial.print(F("[POT] Brake span="));
        Serial.print(bMax - bMin);
        Serial.print(F("  Curve span="));
        Serial.println(cMax - cMin);
        Serial.println(F("[POT] Sweep both pots wider and press rear again."));
      }
      // Save failed: five quick flashes, remain in POTCAL.
      blinkBothLeds(5, 60, 60);
      return;
    }

    savePotCalibration(bMin, bMax, cMin, cMax);
    if (DEBUG_MODE) {
      Serial.println(F("[POT] SAVE OK"));
      Serial.print(F("[POT] Saved Brake min/max: "));
      Serial.print(potBrakeMin);
      Serial.print(F("/"));
      Serial.println(potBrakeMax);
      Serial.print(F("[POT] Saved Curve min/max: "));
      Serial.print(potCurveMin);
      Serial.print(F("/"));
      Serial.println(potCurveMax);
      Serial.println(F("[POT] Exit POT-CAL -> RIJDEN"));
    }

    // Save OK: three clear pulses, then exit.
    blinkBothLeds(3, 120, 100);
    started = false;
    potCalIgnoreFirstRearRelease = false;
    currentMode = RIJDEN;
  }
}

void handleVMinMode() {
  // Timeout check - 8 seconds for vMin mode
  if ((millis() - gVMinLastActivityMs) > VMIN_TIMEOUT_MS) {
    currentMode = RIJDEN;
    modeLock = false;
    if (DEBUG_MODE) Serial.println(F("VMIN timeout -> RIJDEN"));
    return;
  }
  
  if (modeLock) {
    if (topButtonState == HIGH) modeLock = false;
    return;
  }
  
  // Calculate current speedstep from trigger for preview
  float hallPct = triggerTravel01Full(gHallRawAdc);
  int curveSpeedStep = hallToSpeedStepCurve(hallPct, curveStep);
  bool triggerInBottomZone = triggerInBottomDeadzone(gHallRawAdc);
  
  if (triggerInBottomZone) {
    vMinPreviewSpeedStep = 0;  // Trigger in deadzone = vMin will be 0
  } else {
    vMinPreviewSpeedStep = curveSpeedStep;  // Use raw curve speedstep
    
    // Reset timer when trigger moves outside deadzone
    gVMinLastActivityMs = millis();
  }
  
  // Show current preview speedstep (debug)
  static int lastPreviewStep = -1;
  if (DEBUG_MODE && vMinPreviewSpeedStep != lastPreviewStep) {
    Serial.print(F("[VMIN PREVIEW] SpeedStep="));
    Serial.print(vMinPreviewSpeedStep);
    Serial.print(F(" TX="));
    Serial.println(currentSpeed);
    lastPreviewStep = vMinPreviewSpeedStep;
  }
  
  // Rear button PRESS (not release) saves current speedstep as vMin and exits
  if (rearButtonState == LOW && !modeLock) {  // Rear pressed (not release!)
    vMinSpeedStep = vMinPreviewSpeedStep;
    
    Serial.print(F("[VMIN SAVED] SpeedStep="));
    Serial.print(vMinSpeedStep);
    Serial.print(F(" TX="));
    Serial.println(vMinEffectiveTX());
    
    currentMode = RIJDEN;
    modeTimer = 0;
    modeLock = false;
    return;
  }
  
  // Top button exits without saving  
  if (topReleased) {
    if (DEBUG_MODE) Serial.println(F("[VMIN] Exit without saving"));
    currentMode = RIJDEN;
    modeTimer = 0;
  }
}

void updateSettings() {
  if (DEBUG_LAB) {
    brakeStep = 5;   // Neutral (no brake/coast)
    curveStep = 4;   // Linear curve column
    return;
  }
  brakeRawAdc = readAnalogStable(pinBrake);
  curveRawAdc = readAnalogStable(pinCurve);
  brakeStep = adcToPotStep11(brakeRawAdc, potBrakeMin, potBrakeMax);
  curveStep = adcToPotStep11(curveRawAdc, potCurveMin, potCurveMax);
}

void handleDebugLogs() {
  if (DEBUG_MODE && DEBUG_HALL && currentMode != CAL_MODE) {
    static int lastHallLogged = -1;
    if (lastHallLogged < 0 || abs(gHallRawAdc - lastHallLogged) >= MIN_HALL_CHANGE) {
      Serial.print(F("HALL "));
      Serial.println(gHallRawAdc);
      lastHallLogged = gHallRawAdc;
    }
  }

  if (DEBUG_MODE) {
    if (topPressed) Serial.println(F("BTN top pressed"));
    if (topReleased) Serial.println(F("BTN top released"));
    if (rearPressed) Serial.println(F("BTN rear pressed"));
    if (rearReleased) Serial.println(F("BTN rear released"));

    static int lastBrakeStep = -1;
    static int lastCurveStep = -1;
    static int lastBrakeRawLogged = -1000;
    static int lastCurveRawLogged = -1000;
    bool brakeRawChangedEnough = abs(brakeRawAdc - lastBrakeRawLogged) >= inputDeltaSteps;
    bool curveRawChangedEnough = abs(curveRawAdc - lastCurveRawLogged) >= inputDeltaSteps;

    if (DEBUG_POT && (brakeStep != lastBrakeStep || curveStep != lastCurveStep ||
        brakeRawChangedEnough || curveRawChangedEnough)) {
      Serial.print(F("POT "));
      if (brakeStep == 5) {
        Serial.print(F("NeutralStep:"));
      } else if (brakeStep >= 6) {
        Serial.print(F("CoastStep:"));
      } else {
        Serial.print(F("BrakeStep:"));
      }
      Serial.print(brakeStep);
      Serial.print(F(" Raw:"));
      Serial.print(brakeRawAdc);
      Serial.print(F(" CurveStep:"));
      Serial.print(curveStep);
      Serial.print(F(" Raw:"));
      Serial.println(curveRawAdc);
      lastBrakeStep = brakeStep;
      lastCurveStep = curveStep;
      lastBrakeRawLogged = brakeRawAdc;
      lastCurveRawLogged = curveRawAdc;
    }
  }

  if (DEBUG_MODE && DEBUG_TRIGGER) {
    static int lastDbgTx = -1;
    static int lastDbgRaw = -10000;
    if (gDebugSuppressTriggerTxLine) {
      lastDbgTx = currentSpeed;
      lastDbgRaw = raw;
    } else {
      const int pumpHi = constrain(BRAKE_PUMP_ON_TX, 0, 127);
      const int pumpLo = constrain(BRAKE_PUMP_OFF_TX, 0, 127);
      bool txPumpBrake = (currentSpeed != lastDbgTx) &&
                         ((currentSpeed == pumpLo || currentSpeed == pumpHi) &&
                          (lastDbgTx == pumpLo || lastDbgTx == pumpHi));
      bool txMoved = (lastDbgTx < 0) ||
                     (abs((int)currentSpeed - lastDbgTx) >= DEBUG_TRIGGER_TX_HYST) || txPumpBrake;
      bool rawMoved =
          (lastDbgRaw < -5000) || (abs(raw - lastDbgRaw) >= DEBUG_TRIGGER_RAW_HYST);
      if (txMoved || rawMoved) {
        float hallPct = triggerTravel01Full(raw);
        float linearPct = normalizedHallTravel01(raw);
        int linearStep = hallToSpeedStepCurve(linearPct, curveStep);
        int finalStep = (int)((float)currentSpeed * 15.0f / 127.0f + 0.5f);
        Serial.print(F("HallPct="));
        Serial.print(hallPct, 3);
        Serial.print(F(" Raw="));
        Serial.print(raw);
        Serial.print(F(" FinalStep="));
        Serial.print(finalStep);
        Serial.print(F(" LinearStep="));
        Serial.print(linearStep);
        Serial.print(F(" Curve="));
        Serial.println(constrain(curveStep + 2, 2, 10));
        lastDbgTx = currentSpeed;
        lastDbgRaw = raw;
      }
    }
  }
}

void debugNRFStatus() {
  if (!DEBUG_NRF || !nrfAvailable) return;
  static uint8_t lastChannel = 0xFF;
  if (currentChannel != lastChannel) {
    Serial.print(F("NRF channel -> "));
    Serial.println(currentChannel);
    lastChannel = currentChannel;
  }
}