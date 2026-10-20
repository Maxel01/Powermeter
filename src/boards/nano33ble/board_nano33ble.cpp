#include "../../hal/board_config.h"

#if defined(BOARD_NANO_33_BLE)
#include "imu_bmi270.h"

static ImuBmi270 nanoImu(Wire1);
IImuSensor& imu = nanoImu;

void initBoard() {
    // Nano 33 BLE specific initialization (Wire1 internal pullups or power rails if needed)
}

uint8_t getBatteryLevel() {
    // Arduino Nano 33 BLE has no onboard battery divider or LiPo circuit.
    // Default to 100% (or could be wired to an analog pin with custom divider).
    return 100;
}

#endif
