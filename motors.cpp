/* ================================================================
   MOTORS.CPP
   Toyota Fortuner AutoSys v1.0
   Implementasi kontrol motor PWM via LEDC ESP32
   ================================================================ */

#include "motors.h"
#include "config.h"
#include <esp_arduino_version.h>

// ================================================================
// HEADLAMP LEVELING MOTOR
// Driver: H-bridge dengan RPWM/LPWM
// ================================================================
void hlSetMotor(int pwm, bool forward) {
    pwm = constrain(abs(pwm), 0, HL_PWM_MAX);
    if (pwm < 30) pwm = 0;  // deadband agar motor tidak dengung

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    // Arduino ESP32 Core v3.x — ledcWrite pakai pin langsung
    ledcWrite(PIN_HL_RPWM, forward ? pwm : 0);
    ledcWrite(PIN_HL_LPWM, forward ? 0 : pwm);
#else
    // Arduino ESP32 Core v2.x — ledcWrite pakai channel
    ledcWrite(HL_RPWM_CH, forward ? pwm : 0);
    ledcWrite(HL_LPWM_CH, forward ? 0 : pwm);
#endif
}

// ================================================================
// EPB MOTOR
// Driver: H-bridge dengan EN + PWM terpisah per arah
// ramp: referensi ke variabel ramp-up (soft start)
// ================================================================
void epbSetMotor(bool engage, bool release, uint8_t &ramp) {
    if (engage) {
        // Engage: motor putar ke arah kunci
        ramp = (uint8_t)min(220, (int)ramp + 8);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
        ledcWrite(PIN_EPB_R_PWM, ramp);
        ledcWrite(PIN_EPB_L_PWM, 0);
#else
        ledcWrite(EPB_R_CH, ramp);
        ledcWrite(EPB_L_CH, 0);
#endif
        digitalWrite(PIN_EPB_R_EN, HIGH);
        digitalWrite(PIN_EPB_L_EN, LOW);

    } else if (release) {
        // Release: motor putar ke arah buka
        ramp = (uint8_t)min(220, (int)ramp + 8);
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
        ledcWrite(PIN_EPB_L_PWM, ramp);
        ledcWrite(PIN_EPB_R_PWM, 0);
#else
        ledcWrite(EPB_L_CH, ramp);
        ledcWrite(EPB_R_CH, 0);
#endif
        digitalWrite(PIN_EPB_L_EN, HIGH);
        digitalWrite(PIN_EPB_R_EN, LOW);

    } else {
        // Brake/stop: matikan semua
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
        ledcWrite(PIN_EPB_R_PWM, 0);
        ledcWrite(PIN_EPB_L_PWM, 0);
#else
        ledcWrite(EPB_R_CH, 0);
        ledcWrite(EPB_L_CH, 0);
#endif
        digitalWrite(PIN_EPB_R_EN, LOW);
        digitalWrite(PIN_EPB_L_EN, LOW);
        ramp = 0;
    }
}
