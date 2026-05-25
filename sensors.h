/* ================================================================
   SENSORS.H — deklarasi
   Toyota Fortuner AutoSys v1.0
   Sensor utility: speed, temp, current, TPS, TPMS, ultrasonic
   ================================================================ */

#pragma once
#include <Arduino.h>

// Hall sensor ISR
void IRAM_ATTR hallISR();

// Speed calculation dari Hall sensor
float calcSharedSpeed();

// Analog sensors
float readHLTemp();
float readEPBTemp();
float readMotorCurrent();
float kalmanTPS();

// TPMS parser (dari Serial2)
void readTPMS();

// Ultrasonic
void usTriggerPulse(int idx);
int  usMeasureRaw(int idx);
int  usGetSmoothed(int idx);
void usUpdateIndicators(int minDist, bool blink);
void usAutoCalibrate();
