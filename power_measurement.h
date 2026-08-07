#pragma once
#include "HX711.h"
#include "imu_sensor.h"

extern float powerInstant;
extern float powerFiltered;

extern uint16_t crankRevolutions;
extern uint16_t lastCrankTimestamp;

void enablePowerMeasurement();
void loopPowerMeasurement();
void step();
float readAngularVelocity();
float readAcceleratorAngle();
void updateForce();
void updateCadence(float omega, float accAngle);
float getForceAtTime(uint32_t now);
void addPowerSample(float p);
uint16_t getCrankTimestamp();
void disablePowerMeasurement();