#pragma once
#include <Arduino.h>
#include "calibration_storage.h"
#include "scale_calibration.h"
#include "zero_calibration.h"
#include "../ui/status_led.h"

namespace CalStatusFlag {
    constexpr uint8_t LeftConnected              = (1U << 0);
    constexpr uint8_t RightConnected             = (1U << 1);
    constexpr uint8_t LeftOffsetValid            = (1U << 2);
    constexpr uint8_t RightOffsetValid           = (1U << 3);
    constexpr uint8_t LeftScaleValid             = (1U << 4);
    constexpr uint8_t RightScaleValid            = (1U << 5);
    constexpr uint8_t CrankLengthValid           = (1U << 6);
    constexpr uint8_t PartialCalibrationFallback = (1U << 7);
}

// Calibration instances exposed directly (no trivial forwarding wrappers)
extern ZeroCalibrator zeroCalibrator;
extern ScaleCalibrator scaleCalibrator;

// Runtime calibration state consumed by power measurement & BLE
extern bool needsOffsetCompensation;

void initCalibration();
void enableCalibration();
void disableCalibration();
void updateCalibration(uint32_t now, float omega, bool leftUpdated, bool rightUpdated);
void pollZeroCalibration(uint32_t now);

void refreshCalibrationState();
bool applyAndSaveCalibrationConfig(const CalibrationConfig& patch, uint8_t clearMask = 0);
bool startScaleZeroRef(uint8_t channel, uint32_t now);
bool startScaleCalibration(uint8_t channel, float referenceForceN, uint32_t now);

float getCrankLengthM();
bool hasValidCrankLength();
bool isLeftChannelActive();
bool isRightChannelActive();
bool isDualSidedActive();
bool isCalibrationActive();
bool isMissingCalibrationConfig();
bool isPartialCalibrationFallback();
uint8_t getCalibrationStatusFlags();
LedStatusCode getLedStatusCode();
