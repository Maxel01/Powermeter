#pragma once
#include <Arduino.h>
#include "HX711.h"
#include "../hal/board_config.h"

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
void updateForce(uint32_t now);
void updateCadence(float omega, float accAngle);
float getForceAtTime(uint32_t now);
void addPowerSample(float p);
uint16_t getCrankTimestamp();
void disablePowerMeasurement();