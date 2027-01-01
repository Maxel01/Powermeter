#pragma once

// Arduino Nano 33 BLE Rev2 wiring:
// Power rails (shared for both HX711):
//   HX711 GND -> Nano GND
//   HX711 VCC -> Nano 3.3V (or 5V if HX711 board has an onboard 3.3V LDO)
//
// Left crank HX711:
//   DT  -> D2 (Digital Pin 2)
//   SCK -> D3 (Digital Pin 3)
//
// Right crank HX711:
//   DT  -> D4 (Digital Pin 4)
//   SCK -> D5 (Digital Pin 5)
#ifndef PIN_HX711_L_DT
#define PIN_HX711_L_DT 2
#endif
#ifndef PIN_HX711_L_SCK
#define PIN_HX711_L_SCK 3
#endif

#ifndef PIN_HX711_R_DT
#define PIN_HX711_R_DT 4
#endif
#ifndef PIN_HX711_R_SCK
#define PIN_HX711_R_SCK 5
#endif

// Dedicated 4 KB internal flash page at top of 1 MB nRF52840 flash (BOSSA bootloader is at 0x00000..0x10000)
#ifndef BOARD_CAL_FLASH_ADDR
#define BOARD_CAL_FLASH_ADDR 0x000FF000UL
#endif
