#pragma once
#include <Arduino.h>
#include "../hal/board_config.h"

// Public power measurement state consumed by BLE and state management
extern float powerInstant;
extern float powerFiltered;

extern uint16_t crankRevolutions;
extern uint16_t lastCrankTimestamp;

extern bool hx711Connected;

void enablePowerMeasurement();
bool loopPowerMeasurement(uint32_t now);
void step(uint32_t now);
float readAngularVelocity();
float readAcceleratorAngle();
void disablePowerMeasurement();