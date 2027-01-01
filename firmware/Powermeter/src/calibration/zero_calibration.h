#pragma once
#include <Arduino.h>
#include "raw_sample_collector.h"

class LoadCell;

class ZeroCalibrator {
public:
    ZeroCalibrator(LoadCell& leftCell, LoadCell& rightCell);

    bool start(uint32_t now);
    void cancel();
    void update(uint32_t now, float omega, bool leftUpdated, bool rightUpdated);
    void pollBleControlPoint(uint32_t now);

    bool isActive() const { return _collector.isActive(); }

private:
    void applyOffsets();
    void finish(bool success, int16_t responseVal);

    LoadCell*          _cells[2];
    RawSampleCollector _collector;

    bool    _resultReady;
    bool    _success;
    int16_t _responseVal;
};
