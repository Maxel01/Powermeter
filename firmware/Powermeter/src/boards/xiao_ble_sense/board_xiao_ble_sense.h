#pragma once

// Seeed Studio XIAO BLE Sense wiring:
// Power rails (shared for both HX711):
//   HX711 GND -> XIAO GND
//   HX711 VCC -> XIAO 3V3
//
// Left crank HX711:
//   DT  -> D2
//   SCK -> D3
//
// Right crank HX711:
//   DT  -> D4
//   SCK -> D5
#ifndef PIN_HX711_L_DT
#define PIN_HX711_L_DT D2
#endif
#ifndef PIN_HX711_L_SCK
#define PIN_HX711_L_SCK D3
#endif

#ifndef PIN_HX711_R_DT
#define PIN_HX711_R_DT D4
#endif
#ifndef PIN_HX711_R_SCK
#define PIN_HX711_R_SCK D5
#endif

// Dedicated 4 KB internal flash page strictly below UF2 bootloader (0xF4000..0x100000)
#ifndef BOARD_CAL_FLASH_ADDR
#define BOARD_CAL_FLASH_ADDR 0x000ED000UL
#endif
