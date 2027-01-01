#include "zero_calibration.h"
#include "load_cell.h"
#include "power_calculator.h"
#include "../ble/ble_communication.h"
#include "../hal/power_manager.h"
#include "../debug/debug_serial.h"
#include <limits.h>
#include <math.h>

ZeroCalibrator::ZeroCalibrator(LoadCell& leftCell, LoadCell& rightCell, PowerCalculator& powerCalc)
    : _cells{&leftCell, &rightCell},
      _powerCalc(powerCalc) {
    cancel();
}

void ZeroCalibrator::cancel() {
    _active      = false;
    _resultReady = false;
    _success     = false;
    _responseVal = 0;
    _startMs     = 0;
    for (int i = 0; i < 2; ++i) {
        _ch[i] = {false, 0, LONG_MAX, LONG_MIN, 0};
    }
}

bool ZeroCalibrator::start(uint32_t now) {
    bool anyConnected = _cells[0]->isConnected() || _cells[1]->isConnected();
    if (!anyConnected) {
        DEBUG_PRINTLN("[ZeroCal] Failed: No HX711 connected.");
        return false;
    }

    cancel();
    _active  = true;
    _startMs = now;
    for (int i = 0; i < 2; ++i) {
        _ch[i].target = _cells[i]->isConnected();
    }

    DEBUG_PRINT("[ZeroCal] Started (L=");
    DEBUG_PRINT(_ch[0].target ? 1 : 0);
    DEBUG_PRINT(", R=");
    DEBUG_PRINT(_ch[1].target ? 1 : 0);
    DEBUG_PRINT(", samples=");
    DEBUG_PRINT(TARGET_SAMPLES);
    DEBUG_PRINTLN(") - keep crank still.");
    return true;
}

void ZeroCalibrator::finish(bool success, int16_t responseVal) {
    _active      = false;
    _success     = success;
    _responseVal = responseVal;
    _resultReady = true;
}

void ZeroCalibrator::update(uint32_t now, float omega, bool leftUpdated, bool rightUpdated) {
    if (!_active) return;

    if (fabsf(omega) > MAX_OMEGA_RAD_S) {
        DEBUG_PRINTLN("[ZeroCal] Aborted: Crank moved.");
        finish(false, 0);
        return;
    }

    if ((now - _startMs) > TIMEOUT_MS) {
        DEBUG_PRINTLN("[ZeroCal] Aborted: Timeout waiting for HX711 samples.");
        finish(false, 0);
        return;
    }

    const bool updated[2] = {leftUpdated, rightUpdated};
    if (collectSamples(updated)) {
        applyOffsets();
    }
}

bool ZeroCalibrator::collectSamples(const bool updated[2]) {
    bool allDone = true;

    for (int i = 0; i < 2; ++i) {
        Channel& c = _ch[i];
        if (!c.target) continue;

        if (updated[i] && c.count < TARGET_SAMPLES) {
            long raw = _cells[i]->getLastRaw();
            c.sum += raw;
            if (raw < c.minRaw) c.minRaw = raw;
            if (raw > c.maxRaw) c.maxRaw = raw;
            c.count++;
        }
        if (c.count < TARGET_SAMPLES) {
            allDone = false;
        }
    }

    return allDone;
}

void ZeroCalibrator::applyOffsets() {
    for (int i = 0; i < 2; ++i) {
        const Channel& c = _ch[i];
        if (c.target && (c.maxRaw - c.minRaw) > MAX_SPREAD_COUNTS) {
            DEBUG_PRINT("[ZeroCal] Aborted: Channel ");
            DEBUG_PRINT(i);
            DEBUG_PRINT(" spread too high (");
            DEBUG_PRINT(c.maxRaw - c.minRaw);
            DEBUG_PRINTLN(" counts).");
            finish(false, 0);
            return;
        }
    }

    int64_t offsetSum = 0;
    int offsetCount   = 0;
    for (int i = 0; i < 2; ++i) {
        const Channel& c = _ch[i];
        if (!c.target) continue;

        long newOffset = (long)(c.sum / c.count);
        _cells[i]->setOffset(newOffset);
        saveRetainedZeroOffset((uint8_t)i, newOffset);
        _cells[i]->resetForceFilter();
        offsetSum += newOffset;
        offsetCount++;
        DEBUG_PRINT("[ZeroCal] Ch ");
        DEBUG_PRINT(i);
        DEBUG_PRINT(" offset=");
        DEBUG_PRINTLN(newOffset);
    }

    _powerCalc.reset();
    long repOffset = (offsetCount > 0) ? (long)(offsetSum / offsetCount) : 0L;
    int16_t calVal = (int16_t)constrain(repOffset / 100L, -32768L, 32767L);
    DEBUG_PRINT("[ZeroCal] Done | resp=");
    DEBUG_PRINTLN(calVal);

    finish(true, calVal);
}

void ZeroCalibrator::pollBleControlPoint(uint32_t now) {
    uint8_t cpOpCode = 0;
    if (readCyclingPowerControlPointCommand(cpOpCode)) {
        if (cpOpCode == BleCpsControlOpCode::StartOffsetCompensation) {
            if (!start(now)) {
                sendCyclingPowerControlPointResponse(cpOpCode, BleCpsControlResponse::OperationFailed);
            }
        } else {
            sendCyclingPowerControlPointResponse(cpOpCode, BleCpsControlResponse::OpCodeNotSupported);
        }
    }

    if (!_resultReady) return;

    bool ok = _success;
    int16_t val = _responseVal;
    _resultReady = false;

    sendCyclingPowerControlPointResponse(
        BleCpsControlOpCode::StartOffsetCompensation,
        ok ? BleCpsControlResponse::Success : BleCpsControlResponse::OperationFailed,
        ok,
        val
    );
}
