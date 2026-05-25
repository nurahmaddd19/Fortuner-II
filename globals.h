/* ================================================================
   GLOBALS.H
   Toyota Fortuner AutoSys v1.0
   Deklarasi semua variabel global (extern) dan object hardware.
   Definisi sebenarnya ada di globals.cpp
   ================================================================ */

#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <NimBLEDevice.h>
#include <driver/twai.h>
#include "MPU6050_light.h"
#include <Adafruit_MCP23X17.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/queue.h>

#include "types.h"
#include "config.h"

// ================================================================
// HARDWARE OBJECTS
// ================================================================
extern Adafruit_MCP23X17  mcp;
extern MPU6050            mpuObj;
extern Preferences        prefs;

// ================================================================
// BLE OBJECTS
// ================================================================
extern NimBLEServer*          pServer;
extern NimBLECharacteristic*  pOBDChar;
extern NimBLECharacteristic*  pSysChar;
extern bool                   bleConnected;

// ================================================================
// FREERTOS HANDLES
// ================================================================
extern QueueHandle_t      epbSensorQueue;
extern SemaphoreHandle_t  safetyMutex;
extern SemaphoreHandle_t  i2cMutex;
extern SemaphoreHandle_t  obdMutex;
extern SemaphoreHandle_t  tpmsMutex;
extern SemaphoreHandle_t  hvacMutex;

// ================================================================
// SHARED DATA STRUCTURES
// ================================================================
extern epb_state_t      currentEPBState;
extern epb_telemetry_t  epbTelemetry;
extern VehicleData      vd;
extern SharedIMUData    imuData;
extern HVACData         hvacData;
extern volatile bool    hvacCmdPending;

// ================================================================
// HALL SENSOR (ISR)
// ================================================================
extern volatile uint32_t hallPulseCount;
extern volatile uint64_t hallLastTime;
extern volatile uint64_t hallPulsePeriod;

// ================================================================
// SPEED & TEMP (diakses lintas task)
// ================================================================
extern volatile float g_speed_kmh;
extern float          g_hl_temp;
extern float          g_epb_temp;

// ================================================================
// HAZARD & HSA FLAGS
// ================================================================
extern volatile bool     g_hazard_active;
extern volatile bool     g_hsa_active;
extern volatile uint32_t g_hazard_until_ms;
extern volatile uint32_t g_hsa_engage_ms;

// ================================================================
// CAN / OBD
// ================================================================
extern bool     twaiReady;
extern uint32_t lastObdOkMs;

// ================================================================
// HEADLAMP LEVELING STATE
// ================================================================
extern float hlFastPitch, hlSlowPitch, hlBaselinePitch;
extern float hlPitchVel,  hlPredPitch;
extern float hlFastLux,   hlSlowLux;
extern volatile bool hlRelayActive;
extern volatile bool hlSystemFault;
extern unsigned long hlBumpHold;
extern int           hlPotCenter;

// ================================================================
// ULTRASONIC STATE
// ================================================================
extern int  usDistRaw[US_SENSOR_COUNT][US_NUM_SAMPLES];
extern int  usDistance[US_SENSOR_COUNT];
extern int  usCalibOffset[US_SENSOR_COUNT];
extern bool usCalibrated;

// ================================================================
// TPMS STATE
// ================================================================
extern int tp_psi[4];
extern int tp_temp[4];
