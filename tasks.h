/* ================================================================
   TASKS.H
   Toyota Fortuner AutoSys v1.0
   Deklarasi semua FreeRTOS task + helper function

   Task mapping:
   ┌─────────────────────┬──────┬──────┬──────────────────────────┐
   │ Task                │ Core │ Prio │ Fungsi                   │
   ├─────────────────────┼──────┼──────┼──────────────────────────┤
   │ safetyTask          │  0   │  4   │ Watchdog arus & suhu     │
   │ ultrasonicTask      │  0   │  1   │ Blind spot 4 sensor      │
   │ taskOBD2            │  0   │  2   │ OBD2 CAN polling + HVAC  │
   │ taskTPMS            │  0   │  1   │ TPMS serial parser       │
   │ sensorFusionTask    │  1   │  3   │ IMU + Kalman + speed     │
   │ headlampTask        │  1   │  2   │ HL leveling MPC-PID      │
   │ epbControlTask      │  1   │  2   │ EPB + HSA + hazard       │
   │ taskBLE             │  1   │  1   │ BLE JSON notify          │
   └─────────────────────┴──────┴──────┴──────────────────────────┘
   ================================================================ */

#pragma once
#include <Arduino.h>

// ── Core 0 Tasks ──
void safetyTask(void* param);       // Priority 4 — tertinggi
void taskOBD2(void* param);         // Priority 2
void ultrasonicTask(void* param);   // Priority 1
void taskTPMS(void* param);         // Priority 1

// ── Core 1 Tasks ──
void sensorFusionTask(void* param); // Priority 3
void headlampTask(void* param);     // Priority 2
void epbControlTask(void* param);   // Priority 2
// taskBLE ada di ble_handler.h
void taskBLE(void* param);          // Priority 1

// ── Helper ──
bool epbRunSelfTest();
