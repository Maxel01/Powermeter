#pragma once
#include <Arduino.h>
#include "raw_sample_collector.h"

class LoadCell;

enum class ScaleCalResult : uint8_t {
    Idle             = 0,
    InProgress       = 1,
    Success          = 2,
    ErrNotConnected  = 3,
    ErrNoOffset      = 4,
    ErrInvalidParam  = 5,
    ErrMoved         = 6,
    ErrTimeout       = 7,
    ErrUnstable      = 8,
    ErrDeltaTooSmall = 9,
    ErrFlashWrite    = 10,
    ZeroReady        = 11
};

struct ScaleCalStatus {
    ScaleCalResult result;
    uint8_t        channel; // 0 = Left, 1 = Right
    uint16_t       sampleCount;
    uint16_t       targetSamples;
    float          computedScale;
};

class ScaleCalibrator {
public:
    static constexpr double MIN_DELTA_COUNTS = 500.0;   // Minimum load delta from unloaded 90-deg reference
    static constexpr float  MAX_REF_FORCE_N  = 2000.0f; // Sanity upper bound for reference load

    ScaleCalibrator(LoadCell& leftCell, LoadCell& rightCell);

    bool startZeroRef(uint8_t channel, uint32_t now);
    bool start(uint8_t channel, float referenceForceN, uint32_t now);
    void cancel();
    void update(uint32_t now, float omega, bool leftUpdated, bool rightUpdated);

    bool isActive() const { return _collector.isActive(); }
    bool hasZeroRef(uint8_t channel) const;
    bool consumeDirty();
    ScaleCalStatus getStatus() const;

private:
    enum class ScaleCalPhase : uint8_t {
        None    = 0,
        ZeroRef = 1,
        Loaded  = 2
    };

    void finish(ScaleCalResult result, float computedScale = 0.0f);

    LoadCell*          _cells[2];
    RawSampleCollector _collector;
    ScaleCalPhase      _phase;
    bool               _dirty;
    ScaleCalResult     _result;
    uint8_t            _channel;
    float              _referenceForceN;
    float              _computedScale;
    double             _zeroRefRaw[2];
    bool               _hasZeroRef[2];
};
