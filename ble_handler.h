/* ================================================================
   BLE_HANDLER.H — deklarasi
   Toyota Fortuner AutoSys v1.0
   BLE NimBLE server, callbacks, command parser, notify tasks
   ================================================================ */

#pragma once
#include <Arduino.h>

// Init BLE server + karakteristik
void initBLE();

// Task BLE notify (notify OBD & SYS ke dashboard)
void taskBLE(void* param);
