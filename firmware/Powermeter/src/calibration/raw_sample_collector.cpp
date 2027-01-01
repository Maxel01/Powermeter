#include "raw_sample_collector.h"
#include <limits.h>
#include <math.h>

RawSampleCollector::RawSampleCollector() {
    reset();
}

void RawSampleCollector::reset() {
    _active  = false;
    _startMs = 0;
    for (int i = 0; i < 2; ++i) {
        _ch[i] = {false, 0, LONG_MAX, LONG_MIN, 0};
    }
}

bool RawSampleCollector::start(bool targetLeft, bool targetRight, uint32_t now) {
    if (!targetLeft && !targetRight) {
        return false;
    }

    reset();
    _active       = true;
    _startMs      = now;
    _ch[0].target = targetLeft;
    _ch[1].target = targetRight;
    return true;
}

SampleCollectStatus RawSampleCollector::update(
    uint32_t now,
    float omega,
    bool leftUpdated,
    long leftRaw,
    bool rightUpdated,
    long rightRaw,
    bool* sampleAdded
) {
    if (sampleAdded != nullptr) {
        *sampleAdded = false;
    }

    if (!_active) {
        return SampleCollectStatus::Idle;
    }

    if (fabsf(omega) > MAX_OMEGA_RAD_S) {
        _active = false;
        return SampleCollectStatus::ErrMoved;
    }

    if ((now - _startMs) > TIMEOUT_MS) {
        _active = false;
        return SampleCollectStatus::ErrTimeout;
    }

    const bool updated[2] = {leftUpdated, rightUpdated};
    const long raw[2]     = {leftRaw, rightRaw};
    bool allDone          = true;

    for (int i = 0; i < 2; ++i) {
        Channel& c = _ch[i];
        if (!c.target) {
            continue;
        }

        if (updated[i] && c.count < TARGET_SAMPLES) {
            c.sum += raw[i];
            if (raw[i] < c.minRaw) c.minRaw = raw[i];
            if (raw[i] > c.maxRaw) c.maxRaw = raw[i];
            c.count++;
            if (sampleAdded != nullptr) {
                *sampleAdded = true;
            }
        }

        if (c.count < TARGET_SAMPLES) {
            allDone = false;
        }
    }

    if (!allDone) {
        return SampleCollectStatus::Collecting;
    }

    _active = false;

    for (int i = 0; i < 2; ++i) {
        const Channel& c = _ch[i];
        if (c.target && (c.maxRaw - c.minRaw) > MAX_SPREAD_COUNTS) {
            return SampleCollectStatus::ErrUnstable;
        }
    }

    return SampleCollectStatus::Complete;
}

bool RawSampleCollector::isChannelTargeted(uint8_t ch) const {
    return (ch < 2) && _ch[ch].target;
}

uint16_t RawSampleCollector::getSampleCount(uint8_t ch) const {
    return (ch < 2) ? _ch[ch].count : 0;
}

long RawSampleCollector::getAverageRaw(uint8_t ch) const {
    if (ch >= 2 || _ch[ch].count == 0) {
        return 0;
    }
    return static_cast<long>(_ch[ch].sum / static_cast<int64_t>(_ch[ch].count));
}

double RawSampleCollector::getAverageRawPrecise(uint8_t ch) const {
    if (ch >= 2 || _ch[ch].count == 0) {
        return 0.0;
    }
    return static_cast<double>(_ch[ch].sum) / static_cast<double>(_ch[ch].count);
}

long RawSampleCollector::getSpread(uint8_t ch) const {
    if (ch >= 2 || _ch[ch].count == 0) {
        return 0;
    }
    return _ch[ch].maxRaw - _ch[ch].minRaw;
}
