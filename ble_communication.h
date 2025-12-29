#pragma once
#include <ArduinoBLE.h>

void enableBLEAdvertising();
void updateCyclingPowerMeasurementCharacteristic(int16_t power, uint16_t crankRevolutions, uint16_t lastCrankTimestamp);
void disableBLEAdvertising();