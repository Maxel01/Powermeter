#include "cadence_tracker.h"

CadenceTracker::CadenceTracker(float fusionAlpha)
    : _fusionAlpha(fusionAlpha),
      _crankAngle(0.0f),
      _lastAngle(0.0f),
      _revolutions(0),
      _lastCrankTimestamp(0) {
}

void CadenceTracker::reset() {
    _crankAngle = 0.0f;
    _lastAngle = 0.0f;
    _revolutions = 0;
    _lastCrankTimestamp = 0;
}

uint16_t CadenceTracker::computeCrankTimestamp() {
    // BLE Cycling Power unit: 1/1024 s (wraps at 64.0 s); uint64_t avoids 32-bit overflow
    return (uint16_t)(((uint64_t)millis() * 1024ULL) / 1000ULL);
}

bool CadenceTracker::update(float omega, float accAngle, float loopDtS) {
    float predicted = _crankAngle + omega * loopDtS;
    if (predicted >= 2.0f * PI) predicted -= 2.0f * PI;
    if (predicted < 0.0f)        predicted += 2.0f * PI;

    float diff = accAngle - predicted;
    diff = fmodf(diff + PI, 2.0f * PI);
    if (diff < 0.0f) {
        diff += 2.0f * PI;
    }
    diff -= PI;

    _crankAngle = predicted + (1.0f - _fusionAlpha) * diff;
    if (_crankAngle >= 2.0f * PI) _crankAngle -= 2.0f * PI;
    if (_crankAngle < 0.0f)        _crankAngle += 2.0f * PI;

    // Forward-only revolution event at top-dead-center crossing (PI boundary):
    // Require increasing across PI without triggering on a backwards 0 -> 2*PI wrap-around.
    bool revCompleted = false;
    if (_lastAngle < PI && _crankAngle >= PI && (_crankAngle - _lastAngle) < PI) {
        _revolutions++;
        _lastCrankTimestamp = computeCrankTimestamp();
        revCompleted = true;
    }

    _lastAngle = _crankAngle;
    return revCompleted;
}
