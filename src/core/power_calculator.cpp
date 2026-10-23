#include "power_calculator.h"

PowerCalculator::PowerCalculator(uint32_t windowMs, uint32_t loopDtMs)
    : _powerIndex(0),
      _powerBufferFull(false),
      _powerSum(0.0f),
      _powerInstant(0.0f),
      _powerFiltered(0.0f) {
    int requestedSize = (loopDtMs > 0) ? (int)(windowMs / loopDtMs) : 50;
    if (requestedSize > MAX_WINDOW_SIZE) {
        requestedSize = MAX_WINDOW_SIZE;
    } else if (requestedSize < 1) {
        requestedSize = 1;
    }
    _windowSize = requestedSize;
    reset();
}

void PowerCalculator::reset() {
    for (int i = 0; i < MAX_WINDOW_SIZE; ++i) {
        _powerBuffer[i] = 0.0f;
    }
    _powerIndex = 0;
    _powerBufferFull = false;
    _powerSum = 0.0f;
    _powerInstant = 0.0f;
    _powerFiltered = 0.0f;
}

void PowerCalculator::addSample(float instantPower) {
    _powerInstant = instantPower;

    if (_powerBufferFull) {
        _powerSum -= _powerBuffer[_powerIndex];
    }

    _powerBuffer[_powerIndex] = instantPower;
    _powerSum += instantPower;

    _powerIndex++;
    if (_powerIndex >= _windowSize) {
        _powerIndex = 0;
        _powerBufferFull = true;
    }

    if (_powerBufferFull) {
        _powerFiltered = _powerSum / (float)_windowSize;
    } else {
        int count = _powerIndex;
        if (count == 0) count = 1;
        _powerFiltered = _powerSum / (float)count;
    }
}
