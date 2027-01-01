#pragma once
#include <Arduino.h>

namespace CalValidMask {
    constexpr uint8_t ScaleLeft   = (1U << 0);
    constexpr uint8_t ScaleRight  = (1U << 1);
    constexpr uint8_t CrankLength = (1U << 2);
    constexpr uint8_t All         = ScaleLeft | ScaleRight | CrankLength;
}

struct CalibrationConfig {
    uint8_t validMask;     // Bitmask of CalValidMask::*
    float   scaleLeft;     // N / HX711 count
    float   scaleRight;    // N / HX711 count
    float   crankLengthMm; // Crank arm length in mm (e.g. 175.0f)
};

bool isValidScale(float scale);
bool isValidCrankLengthMm(float crankLengthMm);

void initCalibrationStorage();
const CalibrationConfig& getCalibrationConfig();
bool stageCalibrationConfig(const CalibrationConfig& patch, uint8_t clearMask, bool& changedOut);
bool hasPendingCalibrationSave();
bool commitCalibrationConfigToFlash();
