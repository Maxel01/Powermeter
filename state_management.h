#pragma once
#include "ble_communication.h"
#include "power_measurement.h"

enum class PMState {
    NotSet,
    Idle,
    Advertising,
    Measuring
};

const char* toString(PMState s);

extern PMState state;

void loopState();
void enterIdle();
void enterAdvertising();
void enterMeasuring();