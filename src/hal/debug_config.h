#pragma once

// ==============================================================================
// Central Debug Configuration
// ==============================================================================
// Set DEBUG_BUILD to 1 (or pass -DDEBUG_BUILD=1 / -DDEBUG) to enable both
// Serial and BLE debug outputs at once. You can also toggle DEBUG_VIA_SERIAL
// and DEBUG_VIA_BLE individually below.
#ifndef DEBUG_BUILD
    #if defined(DEBUG)
        #define DEBUG_BUILD 1
    #else
        #define DEBUG_BUILD 0
    #endif
#endif

// Individual switches (default to DEBUG_BUILD; set to 1 or 0 to override)
#ifndef DEBUG_VIA_SERIAL
    #define DEBUG_VIA_SERIAL DEBUG_BUILD
#endif

#ifndef DEBUG_VIA_BLE
    #define DEBUG_VIA_BLE DEBUG_BUILD
#endif
