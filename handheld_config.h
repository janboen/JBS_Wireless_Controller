#ifndef HANDHELD_CONFIG_H
#define HANDHELD_CONFIG_H

#include <Arduino.h>

#ifndef CALIB_SERVO_TRIGER
#define CALIB_SERVO_TRIGER false //False is default this feature is only used for lab testing
#endif

// Pins
const int pinBrake = A0;
const int pinCurve = A1;
const int pinCE = A2;
const int pinCSN = A3;
const int pinRearPush = A4;
const int pinTopPush = A5;
const int pinTrigger = A6;
const int pinNoiseSeed = A7;
const int pinTopLed = 2;
const int pinTopLed2 = 3;
const int pinServoCalibration = 9;

constexpr int SERVO_CALIBRATION_STEP_DEG = 2;
constexpr int SERVO_CALIBRATION_SHAKE_DELTA_DEG = 4;
constexpr int SERVO_CALIBRATION_CENTRE_DEG = 90;
constexpr int SERVO_CALIBRATION_DEFAULT_MAX_DEG = 56;
constexpr bool topLed2Present = true; //Only set to false if no second topLed is mounted

// EEPROM
const int EEPROM_ID_ADDR = 10;
const int EEPROM_POT_BRAKE_MIN_ADDR = 20;
const int EEPROM_POT_BRAKE_MAX_ADDR = EEPROM_POT_BRAKE_MIN_ADDR + (int)sizeof(int);
const int EEPROM_POT_CURVE_MIN_ADDR = EEPROM_POT_BRAKE_MAX_ADDR + (int)sizeof(int);
const int EEPROM_POT_CURVE_MAX_ADDR = EEPROM_POT_CURVE_MIN_ADDR + (int)sizeof(int);
const int EEPROM_CHECK_ADDR = 100;
const int EEPROM_POT_CHECK_ADDR = 101;
const byte MAGIC_BYTE = 0x42;
const byte POT_MAGIC_BYTE = 0x5A;

// Radio
const uint64_t basePipe = 0xABCDABCD01LL;

/** Curve and brake pot: 11 discrete positions with indices 0 … POT_STEP_MAX_INDEX. */
const int POT_STEP_MAX_INDEX = 10;
const int POT_STEP_COUNT = POT_STEP_MAX_INDEX + 1;

// --- Trigger (dual N/S magnets, hall A6) ------------------------------------
/** Mechanical travel in degrees. Must be divisible by 5. */
constexpr int triggerTraverse = 45;
constexpr int TRIGGER_DEGREE_STEP_DEG = 5;
constexpr int TRIGGER_DEGREE_KNOTS = (triggerTraverse / TRIGGER_DEGREE_STEP_DEG) + 1;
constexpr int TRIGGER_CAL_ARRAY_MAX = TRIGGER_DEGREE_KNOTS;

static_assert(triggerTraverse % TRIGGER_DEGREE_STEP_DEG == 0,
              "triggerTraverse must be a multiple of TRIGGER_DEGREE_STEP_DEG");
static_assert(TRIGGER_DEGREE_KNOTS <= TRIGGER_CAL_ARRAY_MAX,
              "TRIGGER_DEGREE_KNOTS exceeds TRIGGER_CAL_ARRAY_MAX");

// Calibration curve logic removed - mechanical setup now provides sufficient linearity

#endif
