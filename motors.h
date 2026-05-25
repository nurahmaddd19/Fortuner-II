/* ================================================================
   MOTORS.H — deklarasi
   Toyota Fortuner AutoSys v1.0
   Kontrol motor PWM: Headlamp Leveling & EPB
   ================================================================ */

#pragma once
#include <Arduino.h>

// Headlamp leveling motor
void hlSetMotor(int pwm, bool forward);

// EPB motor dengan ramp-up protection
void epbSetMotor(bool engage, bool release, uint8_t &ramp);
