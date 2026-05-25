/* ================================================================
   TYPES.H
   Toyota Fortuner AutoSys v1.0
   Semua struct, enum, dan tipe data global
   ================================================================ */

#pragma once
#include <Arduino.h>

// ================================================================
// EPB STATE MACHINE
// ================================================================
typedef enum {
    EPB_STATE_BOOT       = 0,
    EPB_STATE_SELF_TEST  = 1,
    EPB_STATE_NORMAL     = 2,
    EPB_STATE_PREDICTIVE = 3,
    EPB_STATE_DEGRADED   = 4,
    EPB_STATE_FAILSAFE   = 5,
} epb_state_t;

// ================================================================
// EPB TELEMETRY (dikirim via FreeRTOS queue ke epbControlTask)
// ================================================================
typedef struct __attribute__((packed)) {
    uint32_t timestamp_us;
    float    speed_kmh;
    float    tps_pct;
    float    pitch_deg;
    float    roll_deg;
    float    accel_x_g;
    float    motor_current_a;
    float    motor_temp_c;
    bool     epb_engaged;
    uint32_t error_code;
    uint8_t  state;
    uint16_t crc16;
    uint32_t pulse_rate_hz;
} epb_telemetry_t;

// ================================================================
// VEHICLE DATA (OBD2 parsed values)
// ================================================================
struct VehicleData {
    // Motion
    uint16_t speed_kph   = 0;
    uint16_t rpm         = 0;
    uint8_t  gear_est    = 0;   // estimated from rpm/speed ratio

    // Temperatures
    // oil_c = Engine Oil Temp (PID 0x5C) — BUKAN ATF!
    // ATF Toyota A750F butuh Toyota proprietary PID
    int16_t  coolant_c   = 0;
    int16_t  oil_c       = 0;
    int16_t  iat_c       = 0;
    int16_t  egt_c       = 0;

    // Engine
    uint8_t  eng_load    = 0;   // %
    uint8_t  throttle    = 0;   // %
    uint8_t  accel_ped   = 0;   // %
    uint16_t map_kpa     = 101;

    // VNT boost — Toyota 2KD-FTV max ~1.8 bar
    float    boost_bar   = 0;
    float    maf_gs      = 0;
    float    fuel_lph    = 0;

    // Smoke opacity heuristic
    // 2KD-FTV AN50 TIDAK memiliki DPF fisik!
    // Ini estimasi berdasarkan load, RPM, MAF — BUKAN data OBD nyata
    float    smoke_pct   = 0;

    // Electrical
    float    batt_v      = 0;

    // Trip
    float    trip_km     = 0;
    float    avg_spd     = 0;
    uint8_t  fuel_pct    = 0;

    // Torque — Toyota 2KD-FTV reference = 300 Nm
    uint16_t torque_ref  = 300;
    uint16_t torque_nm   = 0;

    // Session
    uint32_t runtime_s   = 0;
    uint32_t session_s   = 0;
    uint32_t sample_n    = 0;

    // Diagnostics
    bool     mil_on      = false;
    bool     obd_connected = false;
    uint8_t  dtc_count   = 0;
};

// ================================================================
// IMU SHARED DATA (antara sensorFusionTask dan headlampTask/epbTask)
// ================================================================
struct SharedIMUData {
    float pitch_deg;
    float roll_deg;
    float gyro_x, gyro_y, gyro_z;
    float accel_x, accel_y, accel_z;
    float az_var;                // accel-z variance (road roughness)
    unsigned long timestamp_ms;
};

// ================================================================
// HVAC DATA
// ================================================================
struct HVACData {
    bool     ac_on      = true;
    bool     comp_on    = false;
    bool     rear_def   = false;
    bool     recirc     = false;  // Toyota default: fresh air
    uint8_t  fan_speed  = 3;
    float    set_temp_l = 25.0f;  // Driver zone
    float    set_temp_r = 25.0f;  // Passenger zone
    uint8_t  mode       = 0;
    bool     valid      = false;
    uint32_t rx_ms      = 0;
};
