#pragma once
#include <Arduino.h>
#include <ArduinoBLE.h>

#define DEBUG_VIA_BLE true

void enableDebugBLEAdvertising();
void updateDebugCharacteristic(float omega, float accAngle, float crankAngle, float F_prev, float F_next,
                               uint16_t crankRevolutions, uint16_t lastCrankTimestamp, float F, float torque,
                               float powerInstant, float powerFiltered);