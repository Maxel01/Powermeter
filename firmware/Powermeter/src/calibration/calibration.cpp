#include "calibration.h"
#include "../core/power_measurement.h"
#include "../ble/ble_communication.h"
#include "../debug/debug_serial.h"

ZeroCalibrator zeroCalibrator(leftLoadCell, rightLoadCell);
ScaleCalibrator scaleCalibrator(leftLoadCell, rightLoadCell);

bool needsOffsetCompensation = false;

// Runtime crank length loaded from flash (0.0f = unset/invalid, no hardcoded default)
static float crankLengthM = 0.0f;

static void applyCalibrationConfigToRuntime() {
    const CalibrationConfig& cfg = getCalibrationConfig();

    if (cfg.validMask & CalValidMask::ScaleLeft) {
        leftLoadCell.setScale(cfg.scaleLeft);
    } else {
        leftLoadCell.clearScale();
    }

    if (cfg.validMask & CalValidMask::ScaleRight) {
        rightLoadCell.setScale(cfg.scaleRight);
    } else {
        rightLoadCell.clearScale();
    }

    if (cfg.validMask & CalValidMask::CrankLength) {
        crankLengthM = cfg.crankLengthMm / 1000.0f;
    } else {
        crankLengthM = 0.0f;
    }
}

void initCalibration() {
    initCalibrationStorage();
}

void enableCalibration() {
    applyCalibrationConfigToRuntime();

    leftLoadCell.restoreRetainedOffset();
    rightLoadCell.restoreRetainedOffset();

    zeroCalibrator.cancel();
    scaleCalibrator.cancel();
}

void disableCalibration() {
    zeroCalibrator.cancel();
    scaleCalibrator.cancel();
}

void updateCalibration(uint32_t now, float omega, bool leftUpdated, bool rightUpdated) {
    zeroCalibrator.update(now, omega, leftUpdated, rightUpdated);
    scaleCalibrator.update(now, omega, leftUpdated, rightUpdated);
}

void pollZeroCalibration(uint32_t now) {
    checkSensorConnectivity();
    zeroCalibrator.pollBleControlPoint(now);
}

void refreshCalibrationState() {
    const bool activeLeft  = isLeftChannelActive();
    const bool activeRight = isRightChannelActive();
    const bool dualSided   = activeLeft && activeRight;

    needsOffsetCompensation = (activeLeft && !leftLoadCell.hasValidOffset()) ||
                              (activeRight && !rightLoadCell.hasValidOffset());
    updateBleSensorFeatures(dualSided, activeLeft, activeRight);
}

bool applyAndSaveCalibrationConfig(const CalibrationConfig& patch, uint8_t clearMask) {
    bool changed = false;
    if (!stageCalibrationConfig(patch, clearMask, changed)) {
        return false;
    }
    applyCalibrationConfigToRuntime();
    resetPowerAccumulators();
    refreshCalibrationState();
    return true;
}

bool startScaleZeroRef(uint8_t channel, uint32_t now) {
    if (zeroCalibrator.isActive()) {
        DEBUG_PRINTLN("[ScaleCal] Failed: Zero calibration in progress.");
        return false;
    }
    checkSensorConnectivity();
    return scaleCalibrator.startZeroRef(channel, now);
}

bool startScaleCalibration(uint8_t channel, float referenceForceN, uint32_t now) {
    if (zeroCalibrator.isActive()) {
        DEBUG_PRINTLN("[ScaleCal] Failed: Zero calibration in progress.");
        return false;
    }
    checkSensorConnectivity();
    return scaleCalibrator.start(channel, referenceForceN, now);
}

float getCrankLengthM() {
    return crankLengthM;
}

bool hasValidCrankLength() {
    return crankLengthM > 0.0f;
}

bool isLeftChannelActive() {
    return hasValidCrankLength() && leftCrankConnected && leftLoadCell.hasValidScale();
}

bool isRightChannelActive() {
    return hasValidCrankLength() && rightCrankConnected && rightLoadCell.hasValidScale();
}

bool isDualSidedActive() {
    return isLeftChannelActive() && isRightChannelActive();
}

bool isCalibrationActive() {
    return zeroCalibrator.isActive() || scaleCalibrator.isActive();
}

bool isMissingCalibrationConfig() {
    if (!hasValidCrankLength()) {
        return true;
    }
    return hx711Connected && !isLeftChannelActive() && !isRightChannelActive();
}

bool isPartialCalibrationFallback() {
    if (!hasValidCrankLength() || !leftCrankConnected || !rightCrankConnected) {
        return false;
    }
    return leftLoadCell.hasValidScale() != rightLoadCell.hasValidScale();
}

uint8_t getCalibrationStatusFlags() {
    uint8_t flags = 0;
    if (leftCrankConnected)             flags |= CalStatusFlag::LeftConnected;
    if (rightCrankConnected)            flags |= CalStatusFlag::RightConnected;
    if (leftLoadCell.hasValidOffset())  flags |= CalStatusFlag::LeftOffsetValid;
    if (rightLoadCell.hasValidOffset()) flags |= CalStatusFlag::RightOffsetValid;
    if (leftLoadCell.hasValidScale())   flags |= CalStatusFlag::LeftScaleValid;
    if (rightLoadCell.hasValidScale())  flags |= CalStatusFlag::RightScaleValid;
    if (hasValidCrankLength())          flags |= CalStatusFlag::CrankLengthValid;
    if (isPartialCalibrationFallback()) flags |= CalStatusFlag::PartialCalibrationFallback;
    return flags;
}

LedStatusCode getLedStatusCode() {
    if (!hx711Connected) {
        return LedStatusCode::NoSensor;
    }
    if (isMissingCalibrationConfig()) {
        return LedStatusCode::MissingConfig;
    }
    if (needsOffsetCompensation) {
        return LedStatusCode::NeedsZeroOffset;
    }
    if (isPartialCalibrationFallback()) {
        return LedStatusCode::PartialCalibration;
    }
    return LedStatusCode::Ok;
}
