/* ================================================================
   CONFIG.H
   Toyota Fortuner AutoSys v1.0
   Semua konstanta, pin definition, UUID, threshold
   Satu tempat untuk ubah semua setting hardware & software
   ================================================================ */

#pragma once
#include <Arduino.h>

// ================================================================
// PIN DEFINITIONS
// ================================================================

// Serial TPMS
#define PIN_RX_TPMS       27

// CAN bus (TWAI)
#define PIN_TWAI_TX        4
#define PIN_TWAI_RX       18

// Status LED
#define PIN_LED_STATUS    23

// Ultrasonic echo pins (trigger via MCP23017)
constexpr int US_ECHO_PINS[4] = { 2, 19, 5, 15 };

// Hall sensor (shared EPB + speed)
#define PIN_HALL_SHARED   16

// EPB motor driver
#define PIN_EPB_R_PWM     12
#define PIN_EPB_L_PWM     13
#define PIN_EPB_R_EN      17
#define PIN_EPB_L_EN      14

// Headlamp leveling motor
#define PIN_HL_RPWM       25
#define PIN_HL_LPWM       26

// I2C
#define PIN_SDA           21
#define PIN_SCL           22

// Analog inputs
#define PIN_HL_TEMP       32   // NTC headlamp motor temp
#define PIN_EPB_TEMP      33   // NTC EPB motor temp
#define PIN_EPB_BTN       34   // EPB manual button (active LOW)
#define PIN_HL_LDR        35   // LDR anti-glare sensor
#define PIN_TPS_ADC       37   // Throttle position (analog)
#define PIN_HL_POT        38   // HL leveling manual potentiometer
#define PIN_CURRENT       39   // ACS712 current sensor

// ================================================================
// MCP23017 PIN MAPPING (I2C GPIO expander @ 0x20)
// ================================================================
#define MCP_US_TRIG_0      0   // Ultrasonic trigger — kiri depan
#define MCP_US_TRIG_1      1   // Ultrasonic trigger — kiri belakang
#define MCP_US_TRIG_2      2   // Ultrasonic trigger — kanan depan
#define MCP_US_TRIG_3      3   // Ultrasonic trigger — kanan belakang
#define MCP_LED_KANAN      4   // Indicator LED kanan
#define MCP_LED_KIRI       5   // Indicator LED kiri
#define MCP_BUZZER         6   // Buzzer proximity
#define MCP_HL_RELAY       7   // Anti-glare relay
#define MCP_IGNITION       8   // Ignition sense (INPUT)
#define MCP_BRAKE_SW       9   // Brake switch (INPUT, active LOW)
#define MCP_EPB_ERROR     10   // EPB error LED
#define MCP_EPB_STATUS    11   // EPB status LED
#define MCP_EPB_EMRG      12   // EPB emergency relay
#define MCP_LIMIT_UP      13   // EPB limit switch atas (INPUT_PULLUP)
#define MCP_LIMIT_DN      14   // EPB limit switch bawah (INPUT_PULLUP)
#define MCP_HAZARD        15   // Hazard relay output

// ================================================================
// PWM / LEDC CHANNELS
// ================================================================
#define HL_RPWM_CH         0
#define HL_LPWM_CH         1
#define HL_PWM_FREQ    25000
#define HL_PWM_RES        12   // 12-bit resolution
#define HL_PWM_MAX      3000   // ~73% duty max

#define EPB_R_CH           2
#define EPB_L_CH           3
#define EPB_PWM_FREQ   20000
#define EPB_PWM_RES        8   // 8-bit resolution

// ================================================================
// VEHICLE CONSTANTS — Toyota Fortuner 2KD-FTV 4x2
// ================================================================

// Hall sensor magnets per revolution (EPB wheel)
#define EPB_MAGNETS           48

// Wheel circumference — Fortuner 265/65R17 = ~2980mm
// Verifikasi dengan rolling test empiris!
#define EPB_WHEEL_CIRC_MM     2980.0f

// EPB safety limits
#define EPB_MIN_PULSE_US      1667ULL
#define EPB_MAX_CURRENT_A     4.5f
#define EPB_MAX_TEMP_C        85.0f
#define EPB_SPEED_TIMEOUT_US  2500000ULL

// Hill Start Assist thresholds
#define HSA_PITCH_THRESHOLD   8.0f    // degrees
#define HSA_ENGAGE_SPEED      2.0f    // km/h
#define HSA_RELEASE_TPS      15.0f    // % throttle to release
#define HSA_HOLD_TIMEOUT_MS  3000UL   // max hold time

// Hard brake detection
#define HARD_BRAKE_DECEL_THRESHOLD   3.0f   // km/h per 100ms
#define HARD_BRAKE_MIN_SPEED         8.0f   // km/h

// Hazard flash on hard brake
#define HAZARD_DURATION_MS        5000UL
#define HAZARD_FLASH_INTERVAL      250UL

// ================================================================
// ULTRASONIC SENSOR
// ================================================================
#define US_SENSOR_COUNT    4
#define US_NUM_SAMPLES     5      // median filter samples
#define US_MAX_DIST      400      // cm
#define US_MIN_DIST        2      // cm
#define US_TIMEOUT_US  15000UL    // echo timeout

// ================================================================
// TPMS
// ================================================================
#define TPMS_PACKET_LEN   13
#define TPMS_START_BYTE   0x55

// ================================================================
// HEADLAMP LEVELING
// ================================================================
const float HL_MAX_SLOPE   = 11.0f;   // max pitch correction degrees
const float HL_DEADZONE    = 0.2f;    // degrees dead zone
const int   HL_POT_DEADBAND = 160;    // ADC counts for manual override

// ================================================================
// BLE CONFIGURATION
// ================================================================
#define BLE_DEVICE_NAME    "Fortuner_AutoSys_v1"
#define BLE_SVC_UUID       "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define BLE_CHAR_OBD_UUID  "beb5483e-36e1-4688-b7f5-ea07361b26a8"
#define BLE_CHAR_SYS_UUID  "dead0001-dead-dead-dead-deaddeadc0de"
#define BLE_CHAR_CMD_UUID  "dead0002-dead-dead-dead-deaddeadc0de"
#define BLE_NOTIFY_OBD_MS   100    // OBD notify interval ms
#define BLE_NOTIFY_SYS_MS   200    // SYS notify interval ms

// ================================================================
// OBD2 / CAN
// ================================================================
#define OBD2_TX_ID       0x7DF
#define OBD2_RX_ID       0x7E8
#define OBD2_MODE_LIVE   0x01
#define OBD2_RESP_OFF    0x40
#define OBD2_TIMEOUT_MS   50
#define OBD2_PID_GAP_MS   15

// OBD2 PID list untuk 2KD-FTV
// PID 0x5C = Engine Oil Temp (BUKAN ATF — ATF butuh Toyota proprietary)
// PID 0x78 = EGT Bank1 Sensor1
// "dp" field di JSON = Smoke Opacity Heuristic (bukan DPF — 2KD-FTV no DPF)
constexpr uint8_t PID_TABLE[] = {
    0x0D,  // Vehicle Speed (km/h)
    0x0C,  // Engine RPM
    0x05,  // Coolant Temp (°C)
    0x04,  // Engine Load (%)
    0x0B,  // MAP kPa (VNT boost)
    0x0F,  // Intake Air Temp (°C)
    0x10,  // MAF g/s
    0x11,  // Throttle Position (%)
    0x2F,  // Fuel Tank Level (%)
    0x42,  // Battery Voltage (V)
    0x5C,  // Engine Oil Temp (°C)
    0x5E,  // Fuel Rate (L/h)
    0x49,  // Accel Pedal D (%)
    0x62,  // Actual Torque (%)
    0x63,  // Reference Torque (Nm)
    0x1F,  // Engine Run Time (s)
    0x01,  // MIL / DTC count
    0x78,  // EGT Bank1 Sensor1
};
constexpr int PID_COUNT = sizeof(PID_TABLE) / sizeof(PID_TABLE[0]);

// Torque reference — Toyota 2KD-FTV = 300 Nm
#define TORQUE_REF_NM    300

// ================================================================
// HVAC / AC — Toyota Fortuner AN50 CAN
// ================================================================
// CATATAN: ID berikut estimasi berdasarkan AN50 community research.
// Verifikasi WAJIB dengan sniffing CAN pada kendaraan aktual!
#define HVAC_STATUS_ID       0x3C8   // Toyota Climate Status
#define HVAC_CONTROL_ID      0x3C9   // Toyota Climate Control
#define HVAC_TEMP_MIN        18.0f   // Toyota min 18°C
#define HVAC_TEMP_MAX        32.0f   // Toyota max 32°C
#define HVAC_FAN_MAX         7
#define HVAC_CMD_INTERVAL_MS  200
#define HVAC_TIMEOUT_MS      3000

// ================================================================
// FREERTOS TASK CONFIG
// ================================================================
#define WDT_TIMEOUT_MS    6000

// BLE notify intervals sudah di atas (BLE_NOTIFY_OBD_MS / SYS_MS)
