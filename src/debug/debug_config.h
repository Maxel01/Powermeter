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
