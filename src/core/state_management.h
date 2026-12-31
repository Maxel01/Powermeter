#pragma once
#include "../ble/ble_communication.h"
#include "power_measurement.h"

enum class PMState {
    NotSet,
    Sleep,
    Advertising,
    Measuring
};

const char* toString(PMState s);

extern PMState state;

void loopState();
void enterSleep();
void enterAdvertising();
void enterMeasuring();