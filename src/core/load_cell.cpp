#include "load_cell.h"
#include "../debug/debug_serial.h"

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
      _interruptAttached(false),
      _scale(-0.001024f),
      _offset(-390694),
      _fPrev(0.0f),
      _fNext(0.0f),
      _tPrev(0),
      _tNext(0),
      _lastSampleMs(0),
      _samplePending(false) {
    if (isrIndex < 2) {
        s_instances[isrIndex] = this;
    }
}

void LoadCell::begin() {
    if (!_initialized) {
        // fastProcessor = false, doReset = false:
        // doReset = false is critical to prevent infinite blocking loops when sensor is disconnected!
        _hx.begin(_pinDt, _pinSck, false, false);
        _initialized = true;
    }
}

void LoadCell::enable() {
    begin();
    _hx.power_up();

    // Check with 50ms timeout if sensor is responding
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
    _forceInitialized = false;
    _samplePending = false;
}

void LoadCell::disable() {
    begin();
    _connected = false;
    // Note: Do not detachInterrupt() to prevent Seeeduino mbed double-free crash.
    // HX711 holds DOUT high when powered down, and _connected is set to false.
    _hx.power_down();
}

void LoadCell::onDataReady() {
    if (!_connected) return;
    _lastSampleMs = millis();
    _samplePending = true;
}

bool LoadCell::update(uint32_t now) {
    // If no sample has arrived for > 500ms, mark disconnected
    if (now - _tNext > 500) {
        if (_connected) {
            DEBUG_PRINT("[LoadCell ");
            DEBUG_PRINT(_isrIndex);
            DEBUG_PRINTLN("] Timeout: No data received for > 500ms.");
            _connected = false;
        }
        _fPrev = 0.0f;
        _fNext = 0.0f;
    }

    if (!_samplePending && !_hx.is_ready()) {
        return false;
    }

    uint32_t sampleTime = _samplePending ? _lastSampleMs : now;
    _samplePending = false;

    _connected = true;
    long raw = _hx.read();
    float force = (float)(raw - _offset) * _scale;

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
    if (!_forceInitialized) {
        return 0.0f;
    }

    if (_tNext <= _tPrev) {
        return _fNext;
    }

    // Guard against stale extrapolation
    if (now > _tNext + 100) {
        return _fNext;
    }

    // Midpoint interpolation over [now - loopDtMs, now]
    float slope = (_fNext - _fPrev) / (float)(_tNext - _tPrev);
    float tMid = (float)now - (loopDtMs * 0.5f);
    float fInterp = _fNext + slope * (tMid - (float)_tNext);

    return fInterp;
}
