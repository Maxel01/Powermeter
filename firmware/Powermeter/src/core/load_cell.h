#pragma once
#include <Arduino.h>
#include <limits.h>
#include <math.h>
#include "HX711.h"

class LoadCell {
public:
    LoadCell(uint8_t pinDt, uint8_t pinSck, uint8_t isrIndex = 0);

    void begin();
    void enable();
    void disable();

    bool update(uint32_t now);
    float getForceAtTime(uint32_t now, float loopDtMs = 10.0f) const;

    bool isConnected() const { return _connected; }
    float getFPrev() const { return _fPrev; }
    float getFNext() const { return _fNext; }
    uint32_t getTPrev() const { return _tPrev; }
    uint32_t getTNext() const { return _tNext; }

    void setScale(float scale);
    void clearScale();
    float getScale() const { return _scale; }
    bool hasValidScale() const { return isfinite(_scale) && _scale != 0.0f; }
    void setOffset(long offset);
    void clearOffset();
    bool restoreRetainedOffset();
    long getOffset() const { return _offset; }
    bool hasValidOffset() const { return _offset != INVALID_OFFSET; }
    bool isCalibrated() const { return hasValidScale() && hasValidOffset(); }
    long getLastRaw() const { return _lastRaw; }
    void resetForceFilter();

    static constexpr long INVALID_OFFSET      = LONG_MIN;
    static constexpr float MAX_SINGLE_STEP_N  = 450.0f;

    // Interrupt service callback
    void onDataReady();

private:
    uint8_t _pinDt;
    uint8_t _pinSck;
    uint8_t _isrIndex;

    HX711 _hx;
    bool _initialized;
    bool _connected;
    bool _forceInitialized;
    bool _spikePending;
    bool _interruptAttached;
    float _scale;
    long _offset;
    long _lastRaw;

    float _fPrev;
    float _fNext;
    uint32_t _tPrev;
    uint32_t _tNext;
    uint32_t _lastRawMs;

    volatile uint32_t _lastSampleMs;
    volatile bool _samplePending;

    // Static ISR handlers for up to 2 load cells
    static void isr0();
    static void isr1();
    static LoadCell* s_instances[2];
};
