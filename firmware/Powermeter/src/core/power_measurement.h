#pragma once
#include <Arduino.h>
#include "../hal/board_config.h"
#include "load_cell.h"
#include "power_calculator.h"

// Public power measurement state consumed by BLE and state management
extern float powerInstant;
extern float powerFiltered;

extern uint16_t crankRevolutions;
extern uint16_t lastCrankTimestamp;

extern bool hx711Connected;      // true if at least one sensor is connected
extern bool leftCrankConnected;
extern bool rightCrankConnected;

extern bool pedalBalanceAvailable;
extern uint8_t pedalBalanceHalfPercent; // 0 - 200 (0.5% steps, Left pedal contribution)

// Sensor & calculator instances shared with src/calibration/
extern LoadCell leftLoadCell;
extern LoadCell rightLoadCell;
extern PowerCalculator powerCalculator;

void enablePowerMeasurement();
bool loopPowerMeasurement(uint32_t now);
uint32_t getNextMeasurementDelayMs(uint32_t now);
void step(uint32_t now);
void disablePowerMeasurement();

void checkSensorConnectivity();
void resetPowerAccumulators();
