#pragma once
#include <Arduino.h>
#include "../core/state_management.h"

// Initialize status LED hardware
void initStatusLed();

// Non-blocking update called during main state loop
void updateStatusLed(PMState state, bool sensorError, uint32_t now);

// Immediate feedback when entering a new state (e.g. solid green on measuring, red pulse on sleep)
void notifyStatusLedStateChange(PMState newState);
