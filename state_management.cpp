#include "state_management.h"

PMState state = PMState::NotSet;
unsigned long bleStartTime = 0;

const char* toString(PMState s) {
    switch (s) {
        case PMState::NotSet:         return "NotSet";
        case PMState::Idle:         return "Idle";
        case PMState::Advertising:  return "Advertising";
        case PMState::Measuring:    return "Measuring";
        default:                    return "Unknown";
    }
}

void changeState(PMState newState) {
    Serial.print(toString(state));
    state = newState;
    Serial.print(" -> ");
    Serial.println(toString(state));
}

void enterIdle() {
    disableBLE();
    disablePowerMeasurement();
    enableAccelAnyMotion();
    changeState(PMState::Idle);
}

void enterAdvertising() {
    //enableBLEAdvertising();
    //disableGyro();
    //disableHX711();
    disableAccelAnyMotion();
    bleStartTime = millis();
    changeState(PMState::Advertising);
}