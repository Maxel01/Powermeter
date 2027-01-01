#include "load_cell.h"
#include "../hal/power_manager.h"
#include "../debug/debug_serial.h"
#include <math.h>

LoadCell* LoadCell::s_instances[2] = {nullptr, nullptr};

void LoadCell::isr0() {
    if (s_instances[0]) {
        s_instances[0]->onDataReady();
    }
}

void LoadCell::isr1() {
    if (s_instances[1]) {
        s_instances[1]->onDataReady();
    }
}

LoadCell::LoadCell(uint8_t pinDt, uint8_t pinSck, uint8_t isrIndex)
    : _pinDt(pinDt),
      _pinSck(pinSck),
      _isrIndex(isrIndex),
      _initialized(false),
      _connected(false),
      _forceInitialized(false),
      _spikePending(false),
      _interruptAttached(false),
      _scale(0.0f),
      _offset(INVALID_OFFSET),
      _lastRaw(0),
      _fPrev(0.0f),
      _fNext(0.0f),
      _tPrev(0),
      _tNext(0),
      _lastRawMs(0),
      _lastSampleMs(0),
      _samplePending(false) {
    if (isrIndex < 2) {
        s_instances[isrIndex] = this;
    }
}

void LoadCell::begin() {
    if (!_initialized) {
        // doReset = false prevents blocking when sensor is disconnected
        _hx.begin(_pinDt, _pinSck, false, false);
        _initialized = true;
    }
}

void LoadCell::enable() {
    begin();
    pinMode(_pinDt, INPUT_PULLUP);
    _hx.power_up();

    if (_hx.wait_ready_timeout(100)) {
        _connected = true;
        if (!_interruptAttached) {
            if (_isrIndex == 0) {
                attachInterrupt(digitalPinToInterrupt(_pinDt), isr0, FALLING);
            } else if (_isrIndex == 1) {
                attachInterrupt(digitalPinToInterrupt(_pinDt), isr1, FALLING);
            }
            _interruptAttached = true;
        }
        DEBUG_PRINT("[LoadCell ");
        DEBUG_PRINT(_isrIndex);
        DEBUG_PRINTLN("] Connected and interrupt attached.");
    } else {
        _connected = false;
        DEBUG_PRINT("[LoadCell ");
        DEBUG_PRINT(_isrIndex);
        DEBUG_PRINTLN("] Warning: Sensor not detected or not ready!");
    }

    _tPrev = millis();
    _tNext = millis();
    _lastRawMs = _tNext;
    _forceInitialized = false;
    _spikePending = false;
    _samplePending = false;
}

void LoadCell::disable() {
    _connected = false;
    _samplePending = false;
    // Do not call begin() here: HX711::begin() briefly pulls the shared SCK pin LOW,
    // which would wake the other load cell back up.
    pinMode(_pinSck, OUTPUT);
    digitalWrite(_pinSck, HIGH);
    delayMicroseconds(70);
    // Disconnect DT input buffer and pull-up to eliminate leakage during SYSTEMOFF
    disconnectGpioPin(_pinDt);
}

void LoadCell::onDataReady() {
    if (!_connected) return;
    _lastSampleMs = millis();
    _samplePending = true;
}

bool LoadCell::update(uint32_t now) {
    if (now - _lastRawMs > 500) {
        if (_connected) {
            DEBUG_PRINT("[LoadCell ");
            DEBUG_PRINT(_isrIndex);
            DEBUG_PRINTLN("] Timeout: No data received for > 500ms.");
            _connected = false;
        }
        _fPrev = 0.0f;
        _fNext = 0.0f;
        _spikePending = false;
    }

    if (!_hx.is_ready()) {
        _samplePending = false;
        return false;
    }

    uint32_t sampleTime = _samplePending ? _lastSampleMs : now;

    // Clear _samplePending after read() to discard FALLING edges latched during clocking
    float rawFloat = _hx.read(5);
    _samplePending = false;

    if (_hx.getLastError() != HX711_OK) {
        return false;
    }

    long raw = (long)rawFloat;

    // Reject HX711 bus/rail glitches
    if (raw == -1L || raw == 0L || raw == 8388607L || raw == -8388608L) {
        DEBUG_PRINT("[LoadCell ");
        DEBUG_PRINT(_isrIndex);
        DEBUG_PRINT("] Rejected invalid raw reading: ");
        DEBUG_PRINTLN(raw);
        return false;
    }

    _lastRaw = raw;
    _connected = true;
    _lastRawMs = sampleTime;

    if (!isCalibrated()) {
        resetForceFilter();
        return true;
    }

    float force = (float)(raw - _offset) * _scale;
    if (!isfinite(force) || fabsf(force) > 2500.0f) {
        DEBUG_PRINT("[LoadCell ");
        DEBUG_PRINT(_isrIndex);
        DEBUG_PRINT("] Rejected out-of-range force [N]: ");
        DEBUG_PRINTLN(force, 1);
        resetForceFilter();
        return true;
    }

    // Reject isolated single-sample HX711 read glitches while allowing real sustained steps.
    if (_forceInitialized && (sampleTime - _tNext) < 100 && fabsf(force - _fNext) > MAX_SINGLE_STEP_N) {
        if (!_spikePending) {
            _spikePending = true;
            DEBUG_PRINT("[LoadCell ");
            DEBUG_PRINT(_isrIndex);
            DEBUG_PRINT("] Rejected single-sample spike [N]: ");
            DEBUG_PRINT(_fNext, 1);
            DEBUG_PRINT(" -> ");
            DEBUG_PRINTLN(force, 1);
            return false;
        }
        _spikePending = false;
    } else {
        _spikePending = false;
    }

    if (!_forceInitialized) {
        _fPrev = force;
        _fNext = force;
        _tPrev = sampleTime;
        _tNext = sampleTime;
        _forceInitialized = true;
        return true;
    }

    _fPrev = _fNext;
    _tPrev = _tNext;

    _fNext = force;
    _tNext = sampleTime;
    return true;
}

float LoadCell::getForceAtTime(uint32_t now, float loopDtMs) const {
    if (!_connected || !isCalibrated() || !_forceInitialized) {
        return 0.0f;
    }

    if (_tNext <= _tPrev) {
        return _fNext;
    }

    uint32_t dt = _tNext - _tPrev;
    if (dt < 5) {
        return _fNext;
    }

    // Midpoint interpolation clamped to [_tPrev, _tNext]
    float tMid = (float)now - (loopDtMs * 0.5f);
    if (tMid >= (float)_tNext) {
        return _fNext;
    }
    if (tMid <= (float)_tPrev) {
        return _fPrev;
    }

    float slope = (_fNext - _fPrev) / (float)dt;
    return _fPrev + slope * (tMid - (float)_tPrev);
}

void LoadCell::setScale(float scale) {
    _scale = (isfinite(scale) && scale != 0.0f) ? scale : 0.0f;
    resetForceFilter();
}

void LoadCell::clearScale() {
    _scale = 0.0f;
    resetForceFilter();
}

void LoadCell::setOffset(long offset) {
    _offset = offset;
}

void LoadCell::clearOffset() {
    _offset = INVALID_OFFSET;
    resetForceFilter();
}

bool LoadCell::restoreRetainedOffset() {
    long retainedOffset = 0;
    if (getRetainedZeroOffset(_isrIndex, retainedOffset)) {
        setOffset(retainedOffset);
        DEBUG_PRINT("[ZeroCal] Restored retained offset Ch ");
        DEBUG_PRINT(_isrIndex);
        DEBUG_PRINT(": ");
        DEBUG_PRINTLN(retainedOffset);
        return true;
    }
    clearOffset();
    return false;
}

void LoadCell::resetForceFilter() {
    _fPrev = 0.0f;
    _fNext = 0.0f;
    _forceInitialized = false;
    _spikePending = false;
}
