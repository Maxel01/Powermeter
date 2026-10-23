#pragma once
#include <Arduino.h>

class PowerCalculator {
public:
    static const uint32_t DEFAULT_WINDOW_MS = 500;
    static const uint32_t DEFAULT_LOOP_DT_MS = 10;
    static const int MAX_WINDOW_SIZE = 100; // supports up to 1000ms at 10ms loop

    PowerCalculator(uint32_t windowMs = DEFAULT_WINDOW_MS, uint32_t loopDtMs = DEFAULT_LOOP_DT_MS);

    void reset();
    void addSample(float instantPower);

    float getInstantPower() const { return _powerInstant; }
    float getFilteredPower() const { return _powerFiltered; }

private:
    int _windowSize;
    float _powerBuffer[MAX_WINDOW_SIZE];
    int _powerIndex;
    bool _powerBufferFull;
    float _powerSum;
    float _powerInstant;
    float _powerFiltered;
};
