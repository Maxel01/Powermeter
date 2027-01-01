#pragma once
#include <Arduino.h>

class PowerCalculator {
public:
    static constexpr float COAST_OMEGA_RAD_S = 0.5f;   // ~4.8 RPM threshold for coasting/backpedaling
    static const uint32_t DEFAULT_ACC_RESET_MS = 400;  // Discard partial rev accumulator after 400 ms coasting
    static const uint32_t DEFAULT_GYRO_COAST_MS = 1500; // Drop reported power to 0 W after 1.5 s coasting
    static const uint32_t DEFAULT_COAST_TIMEOUT_MS = 2000; // Fallback timeout without a completed revolution
    static const uint32_t MIN_REV_SAMPLES = 5;

    explicit PowerCalculator(
        uint32_t coastTimeoutMs = DEFAULT_COAST_TIMEOUT_MS,
        uint32_t accResetMs = DEFAULT_ACC_RESET_MS,
        uint32_t gyroCoastMs = DEFAULT_GYRO_COAST_MS
    );

    void reset();
    void addSample(float instantPower, float omega, bool revCompleted, uint32_t nowMs);

    float getInstantPower() const { return _powerInstant; }
    float getFilteredPower() const { return _powerFiltered; }
    bool isCoasting() const { return _coasting; }

private:
    uint32_t _coastTimeoutMs;
    uint32_t _accResetMs;
    uint32_t _gyroCoastMs;
    float _revPowerSum;
    uint32_t _revSampleCount;
    uint32_t _lastRevMs;
    bool _hasLastRev;
    bool _lowOmegaActive;
    uint32_t _lowOmegaSinceMs;
    bool _coasting;
    float _powerInstant;
    float _powerFiltered;
};
