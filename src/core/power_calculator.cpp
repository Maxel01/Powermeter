#include "power_calculator.h"

PowerCalculator::PowerCalculator(uint32_t coastTimeoutMs, uint32_t accResetMs, uint32_t gyroCoastMs)
    : _coastTimeoutMs(coastTimeoutMs),
      _accResetMs(accResetMs),
      _gyroCoastMs(gyroCoastMs),
      _revPowerSum(0.0f),
      _revSampleCount(0),
      _lastRevMs(0),
      _hasLastRev(false),
      _lowOmegaActive(false),
      _lowOmegaSinceMs(0),
      _coasting(false),
      _powerInstant(0.0f),
      _powerFiltered(0.0f) {
}

void PowerCalculator::reset() {
    _revPowerSum = 0.0f;
    _revSampleCount = 0;
    _lastRevMs = 0;
    _hasLastRev = false;
    _lowOmegaActive = false;
    _lowOmegaSinceMs = 0;
    _coasting = false;
    _powerInstant = 0.0f;
    _powerFiltered = 0.0f;
}

void PowerCalculator::addSample(float instantPower, float omega, bool revCompleted, uint32_t nowMs) {
    _powerInstant = instantPower;

    uint32_t lowOmegaDurMs = 0;
    if (omega < COAST_OMEGA_RAD_S) {
        if (!_lowOmegaActive) {
            _lowOmegaActive = true;
            _lowOmegaSinceMs = nowMs;
        }
        lowOmegaDurMs = nowMs - _lowOmegaSinceMs;
    } else {
        _lowOmegaActive = false;
    }
    _coasting = (lowOmegaDurMs >= _accResetMs);

    if (revCompleted) {
        if (_hasLastRev) {
            uint32_t revDurationMs = nowMs - _lastRevMs;
            if (_revSampleCount >= MIN_REV_SAMPLES && revDurationMs <= _coastTimeoutMs) {
                float avgPower = _revPowerSum / (float)_revSampleCount;
                _powerFiltered = (avgPower > 0.0f) ? avgPower : 0.0f;
            } else {
                _powerFiltered = 0.0f;
            }
        }
        // Start accumulating the new crank revolution from this sample.
        _revPowerSum = instantPower;
        _revSampleCount = 1;
        _lastRevMs = nowMs;
        _hasLastRev = true;
        return;
    }

    if (_coasting) {
        // Discard partial revolution data while coasting or backpedaling.
        _revPowerSum = 0.0f;
        _revSampleCount = 0;
        _hasLastRev = false;
    }

    if (lowOmegaDurMs >= _gyroCoastMs) {
        _powerFiltered = 0.0f;
    } else if (_hasLastRev) {
        if ((nowMs - _lastRevMs) > _coastTimeoutMs) {
            // Fallback timeout without a completed revolution: clear and output 0 W.
            _powerFiltered = 0.0f;
            _revPowerSum = 0.0f;
            _revSampleCount = 0;
            _hasLastRev = false;
        } else {
            _revPowerSum += instantPower;
            _revSampleCount++;
        }
    }
}
