#pragma once
#include "../ble/ble_communication.h"
#include "power_measurement.h"

enum class PMState {
    NotSet,
    Idle,
    Advertising,
    Measuring
};

const char* toString(PMState s);

extern PMState state;
extern volatile bool wakeRequested;

void loopState();
void enterIdle();
void enterAdvertising();
void enterMeasuring();