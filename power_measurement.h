#pragma once
#include "HX711.h"
#include "Arduino_BMI270_BMM150.h"

extern float powerInstant;
extern float powerFiltered;

void setupPowerMeasurement();
void loopPowerMeasurement();
void step();
float readAngularVelocity();
void updateForce();
float getForceAtTime(uint32_t now);
void addPowerSample(float p);