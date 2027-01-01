#include "scale_calibration.h"
#include "calibration.h"
#include "calibration_storage.h"
#include "../core/load_cell.h"
#include "../debug/debug_serial.h"

#include <math.h>

ScaleCalibrator::ScaleCalibrator(LoadCell& leftCell, LoadCell& rightCell)
    : _cells{&leftCell, &rightCell},
      _dirty(false),
      _result(ScaleCalResult::Idle),
      _channel(0),
      _referenceForceN(0.0f),
      _computedScale(0.0f) {
}

void ScaleCalibrator::cancel() {
    if (_collector.isActive() || _result != ScaleCalResult::Idle) {
        _collector.reset();
        _result        = ScaleCalResult::Idle;
        _computedScale = 0.0f;
        _dirty         = true;
    }
}

bool ScaleCalibrator::start(uint8_t channel, float referenceForceN, uint32_t now) {
    _collector.reset();
    _computedScale = 0.0f;
    _channel       = (channel < 2) ? channel : 0;

    if (channel >= 2 || !isfinite(referenceForceN) || referenceForceN <= 0.0f || referenceForceN > MAX_REF_FORCE_N) {
        DEBUG_PRINTLN("[ScaleCal] Failed: Invalid channel or reference force.");
        finish(ScaleCalResult::ErrInvalidParam);
        return false;
    }

    if (!_cells[channel]->isConnected()) {
        DEBUG_PRINTLN("[ScaleCal] Failed: Selected HX711 not connected.");
        finish(ScaleCalResult::ErrNotConnected);
        return false;
    }

    if (!_cells[channel]->hasValidOffset()) {
        DEBUG_PRINTLN("[ScaleCal] Failed: Zero offset required first.");
        finish(ScaleCalResult::ErrNoOffset);
        return false;
    }

    _referenceForceN = referenceForceN;
    _collector.start(channel == 0, channel == 1, now);
    _result          = ScaleCalResult::InProgress;
    _dirty           = true;

    DEBUG_PRINT("[ScaleCal] Started Ch ");
    DEBUG_PRINT(channel);
    DEBUG_PRINT(" | F_ref=");
    DEBUG_PRINT(referenceForceN, 2);
    DEBUG_PRINT(" N | samples=");
    DEBUG_PRINTLN(RawSampleCollector::TARGET_SAMPLES);
    return true;
}

void ScaleCalibrator::finish(ScaleCalResult result, float computedScale) {
    _result        = result;
    _computedScale = computedScale;
    _dirty         = true;
}

void ScaleCalibrator::update(uint32_t now, float omega, bool leftUpdated, bool rightUpdated) {
    bool added = false;
    const SampleCollectStatus status = _collector.update(
        now,
        omega,
        leftUpdated, _cells[0]->getLastRaw(),
        rightUpdated, _cells[1]->getLastRaw(),
        &added
    );

    if (added) {
        _dirty = true;
    }

    switch (status) {
        case SampleCollectStatus::ErrMoved:
            DEBUG_PRINTLN("[ScaleCal] Aborted: Crank moved.");
            finish(ScaleCalResult::ErrMoved);
            return;

        case SampleCollectStatus::ErrTimeout:
            DEBUG_PRINTLN("[ScaleCal] Aborted: Timeout waiting for HX711 samples.");
            finish(ScaleCalResult::ErrTimeout);
            return;

        case SampleCollectStatus::ErrUnstable:
            DEBUG_PRINT("[ScaleCal] Aborted: Spread too high (");
            DEBUG_PRINT(_collector.getSpread(_channel));
            DEBUG_PRINTLN(" counts).");
            finish(ScaleCalResult::ErrUnstable);
            return;

        case SampleCollectStatus::Complete:
            break;

        case SampleCollectStatus::Idle:
        case SampleCollectStatus::Collecting:
            return;
    }

    const double avgRaw   = _collector.getAverageRawPrecise(_channel);
    const double deltaRaw = avgRaw - static_cast<double>(_cells[_channel]->getOffset());
    if (fabs(deltaRaw) < MIN_DELTA_COUNTS) {
        DEBUG_PRINT("[ScaleCal] Aborted: Load delta too small (");
        DEBUG_PRINT(deltaRaw, 1);
        DEBUG_PRINTLN(" counts).");
        finish(ScaleCalResult::ErrDeltaTooSmall);
        return;
    }

    const float scale = static_cast<float>(static_cast<double>(_referenceForceN) / deltaRaw);
    CalibrationConfig patch = {0, 0.0f, 0.0f, 0.0f};
    if (_channel == 0) {
        patch.validMask = CalValidMask::ScaleLeft;
        patch.scaleLeft = scale;
    } else {
        patch.validMask  = CalValidMask::ScaleRight;
        patch.scaleRight = scale;
    }

    if (!applyAndSaveCalibrationConfig(patch, 0)) {
        DEBUG_PRINTLN("[ScaleCal] Failed: Could not persist scale to flash.");
        finish(ScaleCalResult::ErrFlashWrite, scale);
        return;
    }

    DEBUG_PRINT("[ScaleCal] Done Ch ");
    DEBUG_PRINT(_channel);
    DEBUG_PRINT(" | scale=");
    DEBUG_PRINTLN(scale, 7);
    finish(ScaleCalResult::Success, scale);
}

bool ScaleCalibrator::consumeDirty() {
    if (!_dirty) {
        return false;
    }
    _dirty = false;
    return true;
}

ScaleCalStatus ScaleCalibrator::getStatus() const {
    ScaleCalStatus s;
    s.result        = _result;
    s.channel       = _channel;
    s.sampleCount   = _collector.getSampleCount(_channel);
    s.targetSamples = RawSampleCollector::TARGET_SAMPLES;
    s.computedScale = _computedScale;
    return s;
}
