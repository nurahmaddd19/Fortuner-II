/* ================================================================
   MAIN.CPP
   Toyota Fortuner AutoSys v1.0
   Entry point: setup() dan loop()

   Struktur file project:
   ├── main.cpp          → setup() + loop()
   ├── config.h          → semua konstanta & pin definition
   ├── types.h           → struct & enum
   ├── globals.h/.cpp    → variabel global (deklarasi & definisi)
   ├── algorithms.h      → Kalman, MPC-PID, Road Classifier
   ├── sensors.h/.cpp    → Hall, NTC, ACS712, TPS, TPMS, US
   ├── motors.h/.cpp     → PWM motor HL & EPB
   ├── obd_can.h/.cpp    → TWAI init, OBD2 parser, HVAC CAN
   ├── ble_handler.h/.cpp→ BLE server, command parser, JSON notify
   └── tasks.h/.cpp      → semua FreeRTOS task

   Library yang dibutuhkan (install via Library Manager):
   ├── NimBLE-Arduino     (h2zero)
   ├── MPU6050_light      (rfetick)
   ├── Adafruit MCP23X17  (Adafruit)
   └── ESP32 Arduino Core >= 2.0.0
   ================================================================ */

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <esp_arduino_version.h>

#include "config.h"
#include "globals.h"
#include "sensors.h"
#include "motors.h"
#include "obd_can.h"
#include "ble_handler.h"
#include "tasks.h"
#include "algorithms.h"

// ── Instance Kalman untuk baseline pitch saat boot ──
static TripleKalman bootKalman;

// ================================================================
// SETUP — dijalankan sekali saat boot
// ================================================================
void setup() {
    Serial.begin(115200);
    delay(300);

    Serial.println("=================================================================");
    Serial.println("   FORTUNER AUTO SYSTEM v1.0");
    Serial.println("   Toyota Fortuner 2.5 D4D (AN50/AN60)");
    Serial.println("   Mesin: 2KD-FTV VNT | Torsi: 300 Nm | A/T: A750F 5-spd 4x2");
    Serial.println("   Ban: 265/65R17 | Keliling: 2980mm");
    Serial.println("=================================================================");

    // ── TPMS Serial ──
    Serial2.begin(9600, SERIAL_8N1, PIN_RX_TPMS, -1);

    // ── Status LED ──
    pinMode(PIN_LED_STATUS, OUTPUT);
    digitalWrite(PIN_LED_STATUS, HIGH);  // HIGH = disconnected

    // ── Watchdog Timer ──
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    esp_task_wdt_config_t wdt_cfg = {
        .timeout_ms   = WDT_TIMEOUT_MS,
        .idle_core_mask = 0,
        .trigger_panic  = true
    };
    esp_task_wdt_reconfigure(&wdt_cfg);
#else
    esp_task_wdt_init(WDT_TIMEOUT_MS / 1000, true);
#endif
    esp_task_wdt_add(NULL);

    // ── I2C ──
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(400000);  // 400kHz Fast Mode

    // ── MCP23017 GPIO Expander ──
    if (!mcp.begin_I2C(0x20)) {
        Serial.println("[FATAL] MCP23017 tidak ditemukan! Cek wiring I2C.");
        while (1) delay(1000);
    }
    // Output pins
    for (uint8_t i = 0; i <= 7; i++) mcp.pinMode(i, OUTPUT);
    mcp.pinMode(MCP_EPB_ERROR,  OUTPUT);
    mcp.pinMode(MCP_EPB_STATUS, OUTPUT);
    mcp.pinMode(MCP_EPB_EMRG,   OUTPUT);
    mcp.pinMode(MCP_HAZARD,     OUTPUT);
    // Input pins
    mcp.pinMode(MCP_IGNITION, INPUT);
    mcp.pinMode(MCP_BRAKE_SW, INPUT);
    mcp.pinMode(MCP_LIMIT_UP, INPUT_PULLUP);
    mcp.pinMode(MCP_LIMIT_DN, INPUT_PULLUP);
    // Initial output states
    mcp.digitalWrite(MCP_US_TRIG_0,  LOW);
    mcp.digitalWrite(MCP_US_TRIG_1,  LOW);
    mcp.digitalWrite(MCP_US_TRIG_2,  LOW);
    mcp.digitalWrite(MCP_US_TRIG_3,  LOW);
    mcp.digitalWrite(MCP_LED_KANAN,  LOW);
    mcp.digitalWrite(MCP_LED_KIRI,   LOW);
    mcp.digitalWrite(MCP_BUZZER,     LOW);
    mcp.digitalWrite(MCP_HL_RELAY,   LOW);
    mcp.digitalWrite(MCP_EPB_ERROR,  LOW);
    mcp.digitalWrite(MCP_EPB_STATUS, LOW);
    mcp.digitalWrite(MCP_EPB_EMRG,   HIGH);  // HIGH = relay aktif (aman)
    mcp.digitalWrite(MCP_HAZARD,     LOW);
    Serial.println("[MCP] MCP23017 OK");

    // ── EPB Motor Pins ──
    pinMode(PIN_EPB_R_PWM, OUTPUT);
    pinMode(PIN_EPB_L_PWM, OUTPUT);
    pinMode(PIN_EPB_R_EN,  OUTPUT);
    pinMode(PIN_EPB_L_EN,  OUTPUT);
    digitalWrite(PIN_EPB_R_EN, LOW);
    digitalWrite(PIN_EPB_L_EN, LOW);

    // ── Hall Sensor ISR ──
    pinMode(PIN_HALL_SHARED, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_HALL_SHARED), hallISR, FALLING);

    // ── EPB Button ──
    pinMode(PIN_EPB_BTN, INPUT_PULLUP);

    // ── Ultrasonic Echo Pins ──
    for (int i = 0; i < US_SENSOR_COUNT; i++)
        pinMode(US_ECHO_PINS[i], INPUT);

    // ── PWM LEDC Setup ──
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    // Core v3.x: ledcAttach pakai pin langsung
    ledcAttach(PIN_HL_RPWM,   HL_PWM_FREQ,  HL_PWM_RES);
    ledcAttach(PIN_HL_LPWM,   HL_PWM_FREQ,  HL_PWM_RES);
    ledcAttach(PIN_EPB_R_PWM, EPB_PWM_FREQ, EPB_PWM_RES);
    ledcAttach(PIN_EPB_L_PWM, EPB_PWM_FREQ, EPB_PWM_RES);
    ledcWrite(PIN_HL_RPWM,   0); ledcWrite(PIN_HL_LPWM,   0);
    ledcWrite(PIN_EPB_R_PWM, 0); ledcWrite(PIN_EPB_L_PWM, 0);
#else
    // Core v2.x: ledcSetup + ledcAttachPin + channel
    ledcSetup(HL_RPWM_CH,   HL_PWM_FREQ,  HL_PWM_RES);
    ledcSetup(HL_LPWM_CH,   HL_PWM_FREQ,  HL_PWM_RES);
    ledcSetup(EPB_R_CH,     EPB_PWM_FREQ, EPB_PWM_RES);
    ledcSetup(EPB_L_CH,     EPB_PWM_FREQ, EPB_PWM_RES);
    ledcAttachPin(PIN_HL_RPWM,   HL_RPWM_CH);
    ledcAttachPin(PIN_HL_LPWM,   HL_LPWM_CH);
    ledcAttachPin(PIN_EPB_R_PWM, EPB_R_CH);
    ledcAttachPin(PIN_EPB_L_PWM, EPB_L_CH);
    ledcWrite(HL_RPWM_CH, 0); ledcWrite(HL_LPWM_CH, 0);
    ledcWrite(EPB_R_CH,   0); ledcWrite(EPB_L_CH,   0);
#endif
    Serial.println("[PWM] LEDC OK");

    // ── MPU6050 IMU ──
    if (mpuObj.begin() != 0) {
        Serial.println("[WARN] MPU6050 gagal init — HL leveling dinonaktifkan");
        hlSystemFault = true;
    } else {
        Serial.println("[IMU] Kalibrasi gyro offset (diam 3 detik)...");
        mpuObj.calcGyroOffsets(true);
        mpuObj.update();
        imuData.accel_x = mpuObj.getAccX();
        imuData.accel_y = mpuObj.getAccY();
        imuData.accel_z = mpuObj.getAccZ();
        Serial.println("[IMU] MPU6050 OK");
    }

    // ── Hitung Baseline Pitch (rata-rata 20 sampel) ──
    float pitchSum = 0;
    for (int i = 0; i < 20; i++) {
        mpuObj.update();
        float ax = mpuObj.getAccX();
        float ay = mpuObj.getAccY();
        float az = mpuObj.getAccZ();
        float rawPitch = atan2f(-ax, sqrtf(ay*ay + az*az)) * 180.0f / PI;
        pitchSum += bootKalman.getAngle(0, rawPitch, mpuObj.getGyroX(), 0.01f);
        delay(50);
    }
    hlBaselinePitch = pitchSum / 20.0f;
    hlPotCenter     = analogRead(PIN_HL_POT);
    Serial.printf("[HL] Baseline pitch=%.2f° pot_center=%d\n",
                  hlBaselinePitch, hlPotCenter);

    // ── Init Ultrasonic buffer ──
    for (int i = 0; i < US_SENSOR_COUNT; i++)
        for (int j = 0; j < US_NUM_SAMPLES; j++)
            usDistRaw[i][j] = US_MAX_DIST;

    // ── Load NVS preferences ──
    prefs.begin("epb", true);
    // Bisa load kalibasi sebelumnya di sini jika diperlukan
    prefs.end();

    // ── CAN / TWAI ──
    if (initTWAI()) {
        twaiReady = true;
        Serial.println("[CAN] TWAI 500kbps OK");
    } else {
        Serial.println("[WARN] TWAI gagal — OBD2 & HVAC nonaktif");
    }

    // ── FreeRTOS Semaphores & Queue ──
    epbSensorQueue = xQueueCreate(20, sizeof(epb_telemetry_t));
    safetyMutex    = xSemaphoreCreateMutex();
    i2cMutex       = xSemaphoreCreateMutex();
    obdMutex       = xSemaphoreCreateMutex();
    tpmsMutex      = xSemaphoreCreateMutex();
    hvacMutex      = xSemaphoreCreateMutex();

    if (!epbSensorQueue || !safetyMutex || !i2cMutex ||
        !obdMutex || !tpmsMutex || !hvacMutex) {
        Serial.println("[FATAL] Gagal buat FreeRTOS handles!");
        while (1) delay(1000);
    }
    Serial.println("[RTOS] Semaphores & queue OK");

    // ── EPB Self Test ──
    currentEPBState = EPB_STATE_SELF_TEST;
    epbRunSelfTest();
    currentEPBState = EPB_STATE_NORMAL;

    // ── BLE ──
    initBLE();

    // ================================================================
    // LAUNCH FREERTOS TASKS
    // ================================================================

    // Core 0 — background tasks
    xTaskCreatePinnedToCore(
        safetyTask,     "Safety",
        8192, NULL, 4, NULL, 0);

    xTaskCreatePinnedToCore(
        taskOBD2,       "OBD2",
        4096, NULL, 2, NULL, 0);

    xTaskCreatePinnedToCore(
        ultrasonicTask, "Ultrasonic",
        8192, NULL, 1, NULL, 0);

    xTaskCreatePinnedToCore(
        taskTPMS,       "TPMS",
        2048, NULL, 1, NULL, 0);

    // Core 1 — real-time control tasks
    xTaskCreatePinnedToCore(
        sensorFusionTask, "SensorFusion",
        8192, NULL, 3, NULL, 1);

    xTaskCreatePinnedToCore(
        headlampTask,   "Headlamp",
        8192, NULL, 2, NULL, 1);

    xTaskCreatePinnedToCore(
        epbControlTask, "EPBControl",
        8192, NULL, 2, NULL, 1);

    xTaskCreatePinnedToCore(
        taskBLE,        "BLE",
        4096, NULL, 1, NULL, 1);

    // Kalibrasi ultrasonik — task sementara, hapus diri sendiri setelah selesai
    xTaskCreatePinnedToCore(
        [](void*) {
            usAutoCalibrate();
            vTaskDelete(NULL);
        },
        "USCal", 4096, NULL, 1, NULL, 0);

    Serial.println("[BOOT] Semua task diluncurkan. System running.");
    Serial.printf("[MEM] Free heap: %u bytes\n", esp_get_free_heap_size());
}

// ================================================================
// LOOP — hanya reset watchdog, semua kerja di FreeRTOS tasks
// ================================================================
void loop() {
    esp_task_wdt_reset();
    vTaskDelay(pdMS_TO_TICKS(100));
}
