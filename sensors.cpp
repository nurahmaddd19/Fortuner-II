/* ================================================================
   SENSORS.CPP
   Toyota Fortuner AutoSys v1.0
   Implementasi sensor: Hall, suhu, arus, TPS, TPMS, ultrasonik
   ================================================================ */

#include "sensors.h"
#include "globals.h"
#include "config.h"
#include <esp_timer.h>

// ================================================================
// HALL SENSOR ISR — dipanggil setiap falling edge
// ================================================================
void IRAM_ATTR hallISR() {
    uint64_t now = (uint64_t)esp_timer_get_time();
    uint64_t gap = now - hallLastTime;
    if (gap > EPB_MIN_PULSE_US) {
        hallPulsePeriod = gap;
        hallPulseCount++;
        hallLastTime = now;
    }
}

// ================================================================
// SPEED CALCULATION (dari Hall sensor)
// Menggunakan wheel circumference Fortuner 265/65R17 = 2980mm
// ================================================================
float calcSharedSpeed() {
    static float s = 0;
    uint64_t now = (uint64_t)esp_timer_get_time();

    noInterrupts();
    uint32_t p  = hallPulseCount;
    uint64_t lp = hallLastTime;
    hallPulseCount = 0;
    interrupts();

    uint64_t elapsed = now - lp;
    if (p > 0 && elapsed > EPB_MIN_PULSE_US && elapsed < EPB_SPEED_TIMEOUT_US) {
        // v = (circumference / magnets / period_us) * 3600 * 1e6 → km/h
        float raw = (EPB_WHEEL_CIRC_MM / EPB_MAGNETS / (float)elapsed) * 3600.0f;
        float alpha = (raw > 150) ? 0.05f : 0.18f;
        s = s * (1.0f - alpha) + raw * alpha;
    } else if (elapsed >= EPB_SPEED_TIMEOUT_US) {
        s *= 0.82f;
        if (s < 0.01f) s = 0;
    }
    return constrain(s, 0, 300);
}

// ================================================================
// ANALOG SENSORS
// ================================================================

// NTC temperature sensor — formula: V = (ADC/4095)*3.3 → T=(V-0.5)*100
float readHLTemp() {
    float v = ((float)analogRead(PIN_HL_TEMP) / 4095.0f) * 3.3f;
    return (v - 0.5f) * 100.0f;
}
float readEPBTemp() {
    float v = ((float)analogRead(PIN_EPB_TEMP) / 4095.0f) * 3.3f;
    return (v - 0.5f) * 100.0f;
}

// ACS712 current sensor — offset 2.5V, sensitivity 185mV/A
float readMotorCurrent() {
    float v = ((float)analogRead(PIN_CURRENT) / 4095.0f) * 3.3f;
    return fabsf((v - 2.5f) / 0.185f);
}

// Kalman-filtered throttle position sensor
float kalmanTPS() {
    static float xe = 0, pe = 1.0f;
    const float Q = 0.1f, R = 5.0f;
    float raw = ((float)analogRead(PIN_TPS_ADC) / 4095.0f) * 100.0f;
    pe += Q;
    float K = pe / (pe + R);
    xe += K * (raw - xe);
    pe = (1.0f - K) * pe;
    return constrain(xe, 0, 100);
}

// ================================================================
// TPMS PARSER (serial2 @9600 baud)
// Packet: [0x55] [sensor_id] [?] [?] [?] [psi] [temp] [?] ...
// ================================================================
void readTPMS() {
    while (Serial2.available() >= TPMS_PACKET_LEN) {
        if (Serial2.read() != TPMS_START_BYTE) continue;

        // Tunggu sisa packet
        uint32_t deadline = millis() + 50;
        while (Serial2.available() < (TPMS_PACKET_LEN - 1) && millis() < deadline)
            vTaskDelay(pdMS_TO_TICKS(1));
        if (Serial2.available() < (TPMS_PACKET_LEN - 1)) break;

        uint8_t buf[TPMS_PACKET_LEN - 1];
        Serial2.readBytes(buf, TPMS_PACKET_LEN - 1);

        // Map sensor ID ke index [FL, FR, RL, RR]
        int idx = -1;
        if      (buf[1] == 0x01) idx = 0;  // FL
        else if (buf[1] == 0x02) idx = 1;  // FR
        else if (buf[1] == 0x03) idx = 2;  // RL
        else if (buf[1] == 0x04) idx = 3;  // RR

        if (idx != -1 && xSemaphoreTake(tpmsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            tp_psi[idx]  = buf[5];
            tp_temp[idx] = buf[6];
            xSemaphoreGive(tpmsMutex);
        }
    }
}

// ================================================================
// ULTRASONIC SENSOR
// ================================================================

// Kirim trigger pulse 10us via MCP23017
void usTriggerPulse(int idx) {
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        uint8_t pin = (uint8_t)(MCP_US_TRIG_0 + idx);
        mcp.digitalWrite(pin, LOW);
        delayMicroseconds(2);
        mcp.digitalWrite(pin, HIGH);
        delayMicroseconds(10);
        mcp.digitalWrite(pin, LOW);
        xSemaphoreGive(i2cMutex);
    }
}

// Ukur jarak satu kali (tanpa smoothing)
int usMeasureRaw(int idx) {
    usTriggerPulse(idx);
    long duration = pulseIn(US_ECHO_PINS[idx], HIGH, US_TIMEOUT_US);
    return duration
        ? constrain((int)((float)duration * 0.034f / 2.0f), US_MIN_DIST, US_MAX_DIST)
        : US_MAX_DIST;
}

// Ukur dengan median filter (US_NUM_SAMPLES sampel)
int usGetSmoothed(int idx) {
    // Shift buffer
    for (int i = US_NUM_SAMPLES - 1; i > 0; i--)
        usDistRaw[idx][i] = usDistRaw[idx][i - 1];
    usDistRaw[idx][0] = usMeasureRaw(idx);

    // Insertion sort untuk median
    int s[US_NUM_SAMPLES];
    for (int i = 0; i < US_NUM_SAMPLES; i++) s[i] = usDistRaw[idx][i];
    for (int i = 1; i < US_NUM_SAMPLES; i++) {
        int key = s[i], j = i - 1;
        while (j >= 0 && s[j] > key) { s[j + 1] = s[j]; j--; }
        s[j + 1] = key;
    }
    return s[US_NUM_SAMPLES / 2];
}

// Update LED & buzzer berdasarkan jarak minimum
void usUpdateIndicators(int minDist, bool blink) {
    bool ledKanan = (usDistance[0] < 200 || usDistance[2] < 200);
    bool ledKiri  = (usDistance[1] < 200 || usDistance[3] < 200);

    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        if (!g_hazard_active) {
            mcp.digitalWrite(MCP_LED_KANAN, (ledKanan && blink) ? HIGH : LOW);
            mcp.digitalWrite(MCP_LED_KIRI,  (ledKiri  && blink) ? HIGH : LOW);
        }
        if      (minDist <= 30)  mcp.digitalWrite(MCP_BUZZER, HIGH);
        else if (minDist <= 100) mcp.digitalWrite(MCP_BUZZER, blink ? HIGH : LOW);
        else                     mcp.digitalWrite(MCP_BUZZER, LOW);
        xSemaphoreGive(i2cMutex);
    }
}

// Kalibrasi offset ultrasonik (async, dipanggil dari task terpisah)
void usAutoCalibrate() {
    Serial.println("[US-CAL] Mulai kalibrasi... jauhkan semua objek (3 detik)");
    delay(3000);

    int cs[US_SENSOR_COUNT][10];
    for (int s = 0; s < 10; s++) {
        for (int i = 0; i < US_SENSOR_COUNT; i++)
            cs[i][s] = usMeasureRaw(i);
        delay(100);
    }
    for (int i = 0; i < US_SENSOR_COUNT; i++) {
        int sum = 0;
        for (int j = 0; j < 10; j++) sum += cs[i][j];
        usCalibOffset[i] = (sum / 10) - 100;
    }
    usCalibrated = true;
    Serial.println("[US-CAL] Kalibrasi selesai!");
}
