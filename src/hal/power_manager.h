#pragma once
#include <Arduino.h>
#include "imu_interface.h"

void initPowerManagerEarly();
bool didWakeFromSystemOff();
uint32_t getBootResetReason();

void disconnectGpioPin(uint8_t arduinoPin);
bool waitForWakePinIdle(IImuSensor& imu, uint32_t timeoutMs = 1000UL);
void enterSystemOff();
