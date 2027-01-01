#pragma once
#include <Arduino.h>
#include "debug_config.h"

#if DEBUG_VIA_SERIAL
    #define DEBUG_SERIAL_BEGIN(baud)              \
        do {                                      \
            Serial.begin(baud);                   \
            while (!Serial && millis() < 2000) {} \
        } while (0)
    #define DEBUG_PRINT(...)   Serial.print(__VA_ARGS__)
    #define DEBUG_PRINTLN(...) Serial.println(__VA_ARGS__)
#else
    #define DEBUG_SERIAL_BEGIN(baud) ((void)0)
    #define DEBUG_PRINT(...)         ((void)0)
    #define DEBUG_PRINTLN(...)       ((void)0)
#endif
