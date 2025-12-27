#pragma once
#include "HX711.h"
#include "Arduino_BMI270_BMM150.h"

extern float powerInstant;
extern float powerFiltered;

extern uint16_t crankRevolutions;
extern uint16_t lastCrankTimestamp;

void setupPowerMeasurement();
void loopPowerMeasurement();
void step();
float readAngularVelocity();
void updateForce();
void updateCadence(float omega);
float getForceAtTime(uint32_t now);
void addPowerSample(float p);
uint16_t getCrankTimestamp();