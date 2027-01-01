#include "zero_calibration.h"
#include "calibration.h"
#include "../core/load_cell.h"
#include "../core/power_measurement.h"
#include "../ble/ble_communication.h"
#include "../hal/power_manager.h"
#include "../debug/debug_serial.h"

ZeroCalibrator::ZeroCalibrator(LoadCell& leftCell, LoadCell& rightCell)
    : _cells{&leftCell, &rightCell} {
    cancel();
}

void ZeroCalibrator::cancel() {
    _collector.reset();
    _resultReady = false;
    _success     = false;
    _responseVal = 0;
}

bool ZeroCalibrator::start(uint32_t now) {
    if (scaleCalibrator.isActive()) {
        DEBUG_PRINTLN("[ZeroCal] Failed: Scale calibration in progress.");
        return false;
    }

    const bool leftConn  = _cells[0]->isConnected();
    const bool rightConn = _cells[1]->isConnected();
    if (!leftConn && !rightConn) {
        DEBUG_PRINTLN("[ZeroCal] Failed: No HX711 connected.");
        return false;
    }

    cancel();
    _collector.start(leftConn, rightConn, now);

    DEBUG_PRINT("[ZeroCal] Started (L=");
    DEBUG_PRINT(leftConn ? 1 : 0);
    DEBUG_PRINT(", R=");
    DEBUG_PRINT(rightConn ? 1 : 0);
    DEBUG_PRINT(", samples=");
    DEBUG_PRINT(RawSampleCollector::TARGET_SAMPLES);
    DEBUG_PRINTLN(") - keep crank still.");
    return true;
}

void ZeroCalibrator::finish(bool success, int16_t responseVal) {
    _collector.reset();
    _success     = success;
    _responseVal = responseVal;
    _resultReady = true;
}

void ZeroCalibrator::update(uint32_t now, float omega, bool leftUpdated, bool rightUpdated) {
    const SampleCollectStatus status = _collector.update(
        now,
        omega,
        leftUpdated, _cells[0]->getLastRaw(),
        rightUpdated, _cells[1]->getLastRaw()
    );

    switch (status) {
        case SampleCollectStatus::ErrMoved:
            DEBUG_PRINTLN("[ZeroCal] Aborted: Crank moved.");
            finish(false, 0);
            break;

        case SampleCollectStatus::ErrTimeout:
            DEBUG_PRINTLN("[ZeroCal] Aborted: Timeout waiting for HX711 samples.");
            finish(false, 0);
            break;

        case SampleCollectStatus::ErrUnstable:
            for (uint8_t i = 0; i < 2; ++i) {
                if (_collector.isChannelTargeted(i) &&
                    _collector.getSpread(i) > RawSampleCollector::MAX_SPREAD_COUNTS) {
                    DEBUG_PRINT("[ZeroCal] Aborted: Channel ");
                    DEBUG_PRINT(i);
                    DEBUG_PRINT(" spread too high (");
                    DEBUG_PRINT(_collector.getSpread(i));
                    DEBUG_PRINTLN(" counts).");
                }
            }
            finish(false, 0);
            break;

        case SampleCollectStatus::Complete:
            applyOffsets();
            break;

        case SampleCollectStatus::Idle:
        case SampleCollectStatus::Collecting:
            break;
    }
}

void ZeroCalibrator::applyOffsets() {
    int64_t offsetSum = 0;
    int offsetCount   = 0;
    for (uint8_t i = 0; i < 2; ++i) {
        if (!_collector.isChannelTargeted(i)) continue;

        long newOffset = _collector.getAverageRaw(i);
        _cells[i]->setOffset(newOffset);
        saveRetainedZeroOffset(i, newOffset);
        _cells[i]->resetForceFilter();
        offsetSum += newOffset;
        offsetCount++;
        DEBUG_PRINT("[ZeroCal] Ch ");
        DEBUG_PRINT(i);
        DEBUG_PRINT(" offset=");
        DEBUG_PRINTLN(newOffset);
    }

    resetPowerAccumulators();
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
