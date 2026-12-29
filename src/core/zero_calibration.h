#pragma once
#include <Arduino.h>

class LoadCell;
class PowerCalculator;

class ZeroCalibrator {
public:
    static constexpr uint16_t TARGET_SAMPLES    = 250;    // ~2.9 s at 86 Hz HX711 ODR
    static constexpr uint32_t TIMEOUT_MS        = 5000;   // Abort if not enough samples arrive
    static constexpr float    MAX_OMEGA_RAD_S   = 0.35f;  // ~3.3 RPM max movement during zeroing
    static constexpr long     MAX_SPREAD_COUNTS = 50000L; // ~50 N peak-to-peak guard against pedal bumps

    ZeroCalibrator(LoadCell& leftCell, LoadCell& rightCell, PowerCalculator& powerCalc);

    bool start(uint32_t now);
    void cancel();
    void update(uint32_t now, float omega, bool leftUpdated, bool rightUpdated);
    void pollBleControlPoint(uint32_t now);

    bool isActive() const { return _active; }

private:
    struct Channel {
        bool     target;
        int64_t  sum;
        long     minRaw;
        long     maxRaw;
        uint16_t count;
    };

    bool collectSamples(const bool updated[2]);
    void applyOffsets();
    void finish(bool success, int16_t responseVal);

    LoadCell*        _cells[2];
    PowerCalculator& _powerCalc;
    Channel          _ch[2];

    bool     _active;
    bool     _resultReady;
    bool     _success;
    int16_t  _responseVal;
    uint32_t _startMs;
};
