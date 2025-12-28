#pragma once
#include <ArduinoBLE.h>

void setupBLE();
void updateCyclingPowerMeasurementCharacteristic(int16_t power, uint16_t crankRevolutions, uint16_t lastCrankTimestamp);
void disableBLE();