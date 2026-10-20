#include "../../hal/board_config.h"

#if defined(BOARD_NANO_33_BLE)
#include "imu_bmi270.h"

static ImuBmi270 nanoImu(Wire1);
IImuSensor& imu = nanoImu;

void initBoard() {
    // Nano 33 BLE specific initialization (Wire1 internal pullups or power rails if needed)
}

#endif
