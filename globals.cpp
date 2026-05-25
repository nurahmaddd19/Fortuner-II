/* ================================================================
   GLOBALS.CPP
   Toyota Fortuner AutoSys v1.0
   Definisi (alokasi memory) semua variabel global
   ================================================================ */

#include "globals.h"

// ── Hardware Objects ──
Adafruit_MCP23X17  mcp;
MPU6050            mpuObj(Wire);
Preferences        prefs;

// ── BLE ──
NimBLEServer*          pServer      = nullptr;
NimBLECharacteristic*  pOBDChar     = nullptr;
NimBLECharacteristic*  pSysChar     = nullptr;
bool                   bleConnected = false;

// ── FreeRTOS Handles ──
QueueHandle_t      epbSensorQueue  = nullptr;
SemaphoreHandle_t  safetyMutex     = nullptr;
SemaphoreHandle_t  i2cMutex        = nullptr;
SemaphoreHandle_t  obdMutex        = nullptr;
SemaphoreHandle_t  tpmsMutex       = nullptr;
SemaphoreHandle_t  hvacMutex       = nullptr;

// ── Shared Data ──
epb_state_t     currentEPBState  = EPB_STATE_BOOT;
epb_telemetry_t epbTelemetry     = {};
VehicleData     vd;
SharedIMUData   imuData          = {};
HVACData        hvacData;
volatile bool   hvacCmdPending   = false;

// ── Hall Sensor ──
volatile uint32_t hallPulseCount  = 0;
volatile uint64_t hallLastTime    = 0;
volatile uint64_t hallPulsePeriod = 0;

// ── Speed & Temp ──
volatile float g_speed_kmh = 0;
float          g_hl_temp   = 25.0f;
float          g_epb_temp  = 25.0f;

// ── Hazard & HSA ──
volatile bool     g_hazard_active  = false;
volatile bool     g_hsa_active     = false;
volatile uint32_t g_hazard_until_ms = 0;
volatile uint32_t g_hsa_engage_ms   = 0;

// ── CAN / OBD ──
bool     twaiReady   = false;
uint32_t lastObdOkMs = 0;

// ── Headlamp State ──
float hlFastPitch    = 0;
float hlSlowPitch    = 0;
float hlBaselinePitch = 0;
float hlPitchVel     = 0;
float hlPredPitch    = 0;
float hlFastLux      = 0;
float hlSlowLux      = 0;
volatile bool hlRelayActive  = false;
volatile bool hlSystemFault  = false;
unsigned long hlBumpHold     = 0;
int           hlPotCenter    = 2048;

// ── Ultrasonic ──
int  usDistRaw[US_SENSOR_COUNT][US_NUM_SAMPLES] = {};
int  usDistance[US_SENSOR_COUNT]                = {};
int  usCalibOffset[US_SENSOR_COUNT]             = { 0, 0, 0, 0 };
bool usCalibrated                               = false;

// ── TPMS ──
int tp_psi[4]  = { 0, 0, 0, 0 };
int tp_temp[4] = { 0, 0, 0, 0 };
