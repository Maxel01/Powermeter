#pragma once

// ==============================================================================
// Independent Debug Feature Switches
// ==============================================================================
// Set each switch independently to 1 (enabled) or 0 (compiled out completely
// for a clean release build). E.g. SERIAL=0 + BLE=1 for untethered battery rides.

#ifndef DEBUG_VIA_SERIAL
#define DEBUG_VIA_SERIAL 0
#endif

#ifndef DEBUG_VIA_BLE
#define DEBUG_VIA_BLE 1
#endif

// BLE debug batching (1..5 samples of 44 bytes per notification; 5 * 44 = 220 B <= ~239 B MTU)
// Effective BLE notify rate = min(100 Hz / DEBUG_BLE_BATCH_SIZE, DEBUG_BLE_MAX_NOTIFY_HZ).
#ifndef DEBUG_BLE_BATCH_SIZE
#define DEBUG_BLE_BATCH_SIZE 4
#endif

#ifndef DEBUG_BLE_MAX_NOTIFY_HZ
#define DEBUG_BLE_MAX_NOTIFY_HZ 25
#endif
