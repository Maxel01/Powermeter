#pragma once
#include <Arduino.h>

class CadenceTracker {
public:
    CadenceTracker(float fusionAlpha = 0.98f);

    void reset();
    // Returns true on the step when a forward crank revolution completes.
    bool update(float omega, float accAngle, float loopDtS);

    float getCrankAngle() const { return _crankAngle; }
    uint16_t getRevolutions() const { return _revolutions; }
    uint16_t getLastCrankTimestamp() const { return _lastCrankTimestamp; }

    static uint16_t computeCrankTimestamp();

private:
    float _fusionAlpha;
    float _crankAngle;
    float _lastAngle;
    uint16_t _revolutions;
    uint16_t _lastCrankTimestamp;
};
