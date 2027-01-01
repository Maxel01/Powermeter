#pragma once
#include <Arduino.h>

enum class SampleCollectStatus : uint8_t {
    Idle,
    Collecting,
    Complete,
    ErrMoved,
    ErrTimeout,
    ErrUnstable
};

class RawSampleCollector {
public:
    static constexpr uint16_t TARGET_SAMPLES    = 250;    // ~2.9 s at 86 Hz HX711 ODR
    static constexpr uint32_t TIMEOUT_MS        = 5000;   // Abort if not enough samples arrive
    static constexpr float    MAX_OMEGA_RAD_S   = 0.35f;  // ~3.3 RPM max movement during calibration
    static constexpr long     MAX_SPREAD_COUNTS = 50000L; // Peak-to-peak guard against bumps/swinging

    RawSampleCollector();

    void reset();
    bool start(bool targetLeft, bool targetRight, uint32_t now);
    SampleCollectStatus update(
        uint32_t now,
        float omega,
        bool leftUpdated,
        long leftRaw,
        bool rightUpdated,
        long rightRaw,
        bool* sampleAdded = nullptr
    );

    bool     isActive() const { return _active; }
    bool     isChannelTargeted(uint8_t ch) const;
    uint16_t getSampleCount(uint8_t ch) const;
    long     getAverageRaw(uint8_t ch) const;
    double   getAverageRawPrecise(uint8_t ch) const;
    long     getSpread(uint8_t ch) const;

private:
    struct Channel {
        bool     target;
        int64_t  sum;
        long     minRaw;
        long     maxRaw;
        uint16_t count;
    };

    Channel  _ch[2];
    bool     _active;
    uint32_t _startMs;
};
