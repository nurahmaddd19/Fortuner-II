/* ================================================================
   ALGORITHMS.H
   Toyota Fortuner AutoSys v1.0
   Triple Kalman Filter, MPC-PID Controller, ML Road Classifier
   ================================================================ */

#pragma once
#include <Arduino.h>

// ================================================================
// TRIPLE KALMAN FILTER
// Digunakan untuk fusi IMU pitch/roll/yaw
// ================================================================
struct TripleKalman {
    float Q_angle[3]   = { 0.0008f, 0.0008f, 0.0008f };
    float Q_bias[3]    = { 0.0025f, 0.0025f, 0.0025f };
    float R_measure[3] = { 0.025f,  0.025f,  0.025f  };
    float angle[3]     = { 0, 0, 0 };
    float bias[3]      = { 0, 0, 0 };
    float P[3][2][2]   = {};
    float rate[3]      = { 0, 0, 0 };

    // Hitung angle axis 'a' dari accelerometer & gyro
    // a=0: pitch | a=1: roll | a=2: yaw
    float getAngle(int a, float newAngle, float newRate, float dt) {
        // Predict
        rate[a]     = newRate - bias[a];
        angle[a]   += dt * rate[a];
        float P00   = P[a][0][0], P01 = P[a][0][1];
        float P10   = P[a][1][0], P11 = P[a][1][1];
        P[a][0][0]  = P00 + dt * (dt * P11 - P01 - P10 + Q_angle[a]);
        P[a][0][1]  = P01 - dt * P11;
        P[a][1][0]  = P10 - dt * P11;
        P[a][1][1]  = P11 + Q_bias[a] * dt;
        // Update
        float S     = P[a][0][0] + R_measure[a];
        float K0    = P[a][0][0] / S;
        float K1    = P[a][1][0] / S;
        float y     = newAngle - angle[a];
        angle[a]   += K0 * y;
        bias[a]    += K1 * y;
        float nP00  = P[a][0][0], nP01 = P[a][0][1];
        P[a][0][0]  = (1.0f - K0) * nP00;
        P[a][0][1]  = (1.0f - K0) * nP01;
        P[a][1][0] -= K1 * nP00;
        P[a][1][1] -= K1 * nP01;
        return angle[a];
    }
};

// ================================================================
// MPC-PID CONTROLLER
// Digunakan untuk kontrol motor headlamp leveling
// Dengan feed-forward, model prediction, thermal compensation
// ================================================================
struct MPC_PID {
    // Base gains
    float kp_base = 3.2f;
    float ki_base = 1.1f;
    float kd       = 0.5f;

    // Active gains (dimodifikasi oleh thermal compensation)
    float kp       = 3.2f;
    float ki       = 1.1f;

    // Internal state
    float i_term        = 0;
    float prev_error    = 0;

    // Feed-forward & model prediction gains
    float ff_gain       = 0.22f;
    float model_gain    = 0.15f;
    float windup_limit  = 2.5f;

    // Hitung output kontrol
    // e = error | ed = error derivative | spd = vehicle speed
    // dt = delta time | pred = predicted pitch
    float compute(float e, float ed, float spd, float dt, float pred) {
        if (dt <= 0) return 0;
        i_term += ki * e * dt;
        i_term  = constrain(i_term, -windup_limit, windup_limit);
        float d_term = kd * (e - prev_error) / dt;
        prev_error   = e;
        // Speed factor: gain lebih rendah saat kecepatan tinggi
        float sf = constrain(1.0f - spd / 140.0f, 0.2f, 1.0f);
        return (kp * e + i_term + d_term + ff_gain * ed + model_gain * pred) * sf;
    }

    void reset() { i_term = 0; prev_error = 0; }

    // Kompensasi termal: gain turun saat motor panas
    void applyThermalCompensation(float temp) {
        float f = temp - 25.0f;
        kp = max(kp_base * (1.0f - f * 0.0008f), 0.1f);
        ki = max(ki_base * (1.0f - f * 0.001f),  0.01f);
    }
};

// ================================================================
// ML ROAD CLASSIFIER
// Klasifikasi tipe jalan dari variance IMU
// 0=Smooth | 1=Urban | 2=Rough | 3=Off-road | 4=Gravel | 5=Track
// ================================================================
struct ML_RoadClassifier {
    float history[30]       = {};
    float accel_history[30] = {};
    int   idx               = 0;
    int   type              = 0;
    float roughness         = 0;

    // Update dengan pitch rate, accel variance, yaw rate
    void update(float pitchRate, float accelVar, float yawRate) {
        history[idx]       = pitchRate * 0.6f + accelVar * 0.3f + yawRate * 0.1f;
        accel_history[idx] = accelVar;
        idx = (idx + 1) % 30;

        float avg = 0, aa = 0;
        for (int i = 0; i < 30; i++) { avg += history[i]; aa += accel_history[i]; }
        avg /= 30; aa /= 30;

        float var = 0;
        for (int i = 0; i < 30; i++) var += sq(history[i] - avg);
        var = sqrtf(var / 30.0f);

        roughness = var;
        type = (var > 1.8f || aa > 1.2f) ? 5 :
               (var > 1.5f)               ? 4 :
               (var > 1.1f)               ? 3 :
               (var > 0.75f)              ? 2 :
               (var > 0.4f)               ? 1 : 0;
    }
};
