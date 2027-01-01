#pragma once
#include <Arduino.h>

enum class PMState;

enum class LedStatusCode : uint8_t {
    Ok                 = 0,
    NoSensor           = 1,
    MissingConfig      = 2,
    NeedsZeroOffset    = 3,
    PartialCalibration = 4
};

// Non-blocking update called during main state loop
void updateStatusLed(PMState state, LedStatusCode statusCode, uint32_t now);

// Immediate feedback when entering a new state (e.g. solid green on measuring, red pulse on sleep)
void notifyStatusLedStateChange(PMState newState);
