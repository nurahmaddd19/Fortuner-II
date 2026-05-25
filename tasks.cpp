/* ================================================================
   TASKS.CPP
   Toyota Fortuner AutoSys v1.0
   Implementasi semua FreeRTOS task

   Urutan include penting — globals.h harus pertama
   ================================================================ */

#include "tasks.h"
#include "globals.h"
#include "config.h"
#include "sensors.h"
#include "motors.h"
#include "obd_can.h"
#include "algorithms.h"
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <esp_crc.h>
#include <esp_arduino_version.h>

// ── Instance algoritma (lokal per-task) ──
static TripleKalman    hlKalman;
static MPC_PID         hlPID;
static ML_RoadClassifier hlRoad;

// road type untuk BLE notify (extern agar taskBLE bisa baca)
int g_road_type = 0;

// ================================================================
// EPB SELF TEST
// Dipanggil saat boot dari setup()
// ================================================================
bool epbRunSelfTest() {
    Serial.println("[SELF TEST] Memulai EPB self-test...");

    // Cek Hall sensor
    uint32_t t0 = (uint32_t)millis();
    bool hallOK = false;
    while (millis() - t0 < 500) {
        if (hallPulseCount > 0) { hallOK = true; break; }
        delay(10);
    }
    if (!hallOK) Serial.println("[SELF TEST] WARN: Hall sensor diam (normal jika roda diam)");

    // Cek IMU
    bool imuOK = false;
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
        imuOK = (imuData.accel_x != 0.0f ||
                 imuData.accel_y != 0.0f ||
                 imuData.accel_z != 0.0f);
        xSemaphoreGive(i2cMutex);
    }
    if (!imuOK) {
        Serial.println("[SELF TEST] FAIL: IMU tidak merespons!");
        return false;
    }

    Serial.println("[SELF TEST] OK");
    return true;
}

// ================================================================
// SAFETY TASK — Core 0, Priority 4
// Watchdog: arus motor, suhu motor, hazard flash
// Jika terdeteksi over-current/temp → FAILSAFE
// ================================================================
void safetyTask(void* param) {
    (void)param;
    esp_task_wdt_add(NULL);
    TickType_t lastWake = xTaskGetTickCount();

    static uint32_t hazardTimer = 0;
    static bool     hazardState = false;

    while (1) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1));

        if (xSemaphoreTake(safetyMutex, pdMS_TO_TICKS(1)) != pdTRUE) {
            esp_task_wdt_reset();
            continue;
        }

        float current = readMotorCurrent();
        float epbTemp = readEPBTemp();
        float hlTemp  = readHLTemp();
        g_epb_temp    = epbTemp;
        g_hl_temp     = hlTemp;

        uint32_t now = (uint32_t)millis();

        // ── Hazard Flash ──
        if (g_hazard_active) {
            if (now >= g_hazard_until_ms) {
                g_hazard_active = false;
            } else if (now - hazardTimer >= HAZARD_FLASH_INTERVAL) {
                hazardState = !hazardState;
                hazardTimer = now;
                if (xSemaphoreTake(i2cMutex, 0) == pdTRUE) {
                    uint8_t s = hazardState ? HIGH : LOW;
                    mcp.digitalWrite(MCP_LED_KANAN, s);
                    mcp.digitalWrite(MCP_LED_KIRI,  s);
                    mcp.digitalWrite(MCP_HAZARD,    s);
                    xSemaphoreGive(i2cMutex);
                }
            }
        } else if (hazardState) {
            // Pastikan hazard mati saat selesai
            hazardState = false;
            if (xSemaphoreTake(i2cMutex, 0) == pdTRUE) {
                mcp.digitalWrite(MCP_LED_KANAN, LOW);
                mcp.digitalWrite(MCP_LED_KIRI,  LOW);
                mcp.digitalWrite(MCP_HAZARD,    LOW);
                xSemaphoreGive(i2cMutex);
            }
        }

        // ── Over-Current / Over-Temp Protection ──
        bool overProtect = (current > EPB_MAX_CURRENT_A) ||
                           (epbTemp > EPB_MAX_TEMP_C)    ||
                           (hlTemp  > EPB_MAX_TEMP_C);

        if (overProtect && currentEPBState != EPB_STATE_FAILSAFE) {
            Serial.printf("[SAFETY] PROTECTION! cur=%.2fA epbT=%.1f hlT=%.1f\n",
                          current, epbTemp, hlTemp);

            // Matikan semua motor
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
            ledcWrite(PIN_HL_RPWM,   0); ledcWrite(PIN_HL_LPWM,   0);
            ledcWrite(PIN_EPB_R_PWM, 0); ledcWrite(PIN_EPB_L_PWM, 0);
#else
            ledcWrite(HL_RPWM_CH, 0); ledcWrite(HL_LPWM_CH, 0);
            ledcWrite(EPB_R_CH,   0); ledcWrite(EPB_L_CH,   0);
#endif
            digitalWrite(PIN_EPB_R_EN, LOW);
            digitalWrite(PIN_EPB_L_EN, LOW);
            hlSystemFault   = true;
            currentEPBState = EPB_STATE_FAILSAFE;

            if (xSemaphoreTake(i2cMutex, 0) == pdTRUE) {
                mcp.digitalWrite(MCP_EPB_EMRG,  LOW);
                mcp.digitalWrite(MCP_EPB_ERROR, HIGH);
                xSemaphoreGive(i2cMutex);
            }
        }

        esp_task_wdt_reset();
        xSemaphoreGive(safetyMutex);
    }
}

// ================================================================
// SENSOR FUSION TASK — Core 1, Priority 3
// Update IMU MPU6050, hitung kecepatan Hall sensor,
// susun paket telemetri EPB dan kirim ke queue
// ================================================================
void sensorFusionTask(void* param) {
    (void)param;
    TickType_t lastWake = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(5));

        // Update IMU
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            mpuObj.update();
            imuData.pitch_deg = mpuObj.getAngleX();
            imuData.roll_deg  = mpuObj.getAngleY();
            imuData.gyro_x    = mpuObj.getGyroX();
            imuData.gyro_y    = mpuObj.getGyroY();
            imuData.gyro_z    = mpuObj.getGyroZ();
            imuData.accel_x   = mpuObj.getAccX();
            imuData.accel_y   = mpuObj.getAccY();
            imuData.accel_z   = mpuObj.getAccZ();

            // az variance untuk road roughness
            static float prevAz = 0;
            float az = imuData.accel_z;
            imuData.az_var = 0.94f * imuData.az_var + 0.06f * fabsf(az - prevAz);
            prevAz = az;
            imuData.timestamp_ms = millis();
            xSemaphoreGive(i2cMutex);
        }

        // Update kecepatan
        g_speed_kmh = calcSharedSpeed();

        // Susun paket telemetri EPB
        epb_telemetry_t pkt = {};
        pkt.timestamp_us    = (uint32_t)esp_timer_get_time();
        pkt.speed_kmh       = g_speed_kmh;
        pkt.tps_pct         = kalmanTPS();
        pkt.pitch_deg       = imuData.pitch_deg;
        pkt.roll_deg        = imuData.roll_deg;
        pkt.accel_x_g       = imuData.accel_x;
        pkt.motor_current_a = readMotorCurrent();
        pkt.motor_temp_c    = g_epb_temp;
        pkt.state           = (uint8_t)currentEPBState;
        pkt.crc16           = esp_crc16_le(0,
                                (const uint8_t*)&pkt,
                                sizeof(epb_telemetry_t) - 2);
        xQueueSend(epbSensorQueue, &pkt, 0);
    }
}

// ================================================================
// HEADLAMP TASK — Core 1, Priority 2
// Auto-leveling headlamp dengan MPC-PID + Kalman filter
// Anti-glare relay via LDR sensor
// Road classifier menghentikan koreksi di jalan kasar
// ================================================================
void headlampTask(void* param) {
    (void)param;
    TickType_t lastWake = xTaskGetTickCount();
    float prevPitch = 0;

    while (1) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(10));

        // Failsafe: hentikan semua
        if (hlSystemFault || currentEPBState == EPB_STATE_FAILSAFE) {
            hlSetMotor(0, true);
            hlPID.reset();
            continue;
        }

        const float dt = 0.010f;
        float ax, ay, az, gx, gy, gz, azv, gza;

        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(3)) == pdTRUE) {
            ax  = imuData.accel_x;  ay  = imuData.accel_y;  az  = imuData.accel_z;
            gx  = imuData.gyro_x;   gy  = imuData.gyro_y;   gz  = imuData.gyro_z;
            azv = imuData.az_var;   gza = fabsf(gz);
            xSemaphoreGive(i2cMutex);
        } else continue;

        // Hitung pitch & roll dari accelerometer
        float rawPitch = atan2f(-ax, sqrtf(ay*ay + az*az)) * 180.0f / PI;
        float rawRoll  = atan2f( ay, sqrtf(ax*ax + az*az)) * 180.0f / PI;

        // Kalman filter
        float kPitch = hlKalman.getAngle(0, rawPitch, gx, dt);
        float kRoll  = hlKalman.getAngle(1, rawRoll,  gy, dt);
        float rollComp = kRoll * 0.05f;  // koreksi minor dari roll

        // Velocity & prediction
        hlPitchVel  = (kPitch - prevPitch) / dt;
        hlPredPitch = kPitch + hlPitchVel * dt * 0.4f;
        prevPitch   = kPitch;

        // Slow/fast filter untuk baseline separation
        hlFastPitch = 0.55f  * kPitch + 0.45f  * hlFastPitch;
        hlSlowPitch = 0.008f * kPitch + 0.992f * hlSlowPitch;

        // Road classification & thermal compensation
        hlRoad.update(hlPitchVel, azv, gza);
        g_road_type = hlRoad.type;
        hlPID.applyThermalCompensation(g_hl_temp);

        float speed = g_speed_kmh;

        // ── Stop conditions ──
        bool tooRough   = (hlRoad.type >= 4);
        bool tooSteep   = (fabsf(hlSlowPitch - hlBaselinePitch) > HL_MAX_SLOPE);
        bool toSlow     = (speed < 1.5f);
        bool bumpHolding = (millis() < hlBumpHold);
        bool relayOn    = hlRelayActive;

        if (relayOn || bumpHolding || tooRough || tooSteep || toSlow) {
            hlSetMotor(0, true);
            hlPID.reset();
            continue;
        }

        // ── Manual override via potentiometer ──
        int pot = analogRead(PIN_HL_POT);
        if (abs(pot - hlPotCenter) > HL_POT_DEADBAND) {
            float target = (float)map(pot, 0, 4095, -16, 16);
            float err    = target - kPitch;
            hlSetMotor(constrain((int)(fabsf(err) * 110), 0, HL_PWM_MAX), err > 0);
            continue;
        }

        // ── Anti-glare relay (via LDR) ──
        int ldr = analogRead(PIN_HL_LDR);
        hlFastLux = 0.75f * (float)ldr + 0.25f * hlFastLux;
        hlSlowLux = 0.005f * (float)ldr + 0.995f * hlSlowLux;
        float luxDelta  = hlFastLux - hlSlowLux;
        bool glareFlash  = (luxDelta > 900 || hlFastLux > 4000);
        bool glareSwing  = (luxDelta > 600 && speed > 20);
        bool triggerRelay = false;

        if ((glareFlash || glareSwing) && speed > 10) {
            triggerRelay = true;
            hlBumpHold   = millis() + 2500;
            if (!hlRelayActive) {
                if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    mcp.digitalWrite(MCP_HL_RELAY, HIGH);
                    xSemaphoreGive(i2cMutex);
                }
                hlRelayActive = true;
            }
        }
        if (hlRelayActive && !triggerRelay && millis() > hlBumpHold + 3000) {
            if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                mcp.digitalWrite(MCP_HL_RELAY, LOW);
                xSemaphoreGive(i2cMutex);
            }
            hlRelayActive = false;
        }

        // ── MPC-PID leveling ──
        float error = -(hlFastPitch - hlSlowPitch) + hlPredPitch * 0.25f + rollComp;
        if (fabsf(error) < HL_DEADZONE) {
            hlSetMotor(0, true);
            continue;
        }
        float ctrl = hlPID.compute(error, hlPitchVel, speed, dt, hlPredPitch);
        hlSetMotor(constrain((int)(fabsf(ctrl) * 90), 40, HL_PWM_MAX), ctrl > 0);
    }
}

// ================================================================
// EPB CONTROL TASK — Core 1, Priority 2
// Auto engage/release, Hill Start Assist (HSA),
// Hard brake hazard detection, limit switch protection
// ================================================================
void epbControlTask(void* param) {
    (void)param;
    TickType_t lastWake = xTaskGetTickCount();
    static uint8_t ramp = 0;

    // Hard brake detection state
    static float    prevSpeed   = 0;
    static uint32_t prevSpeedTs = 0;

    while (1) {
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(1));

        if (currentEPBState == EPB_STATE_FAILSAFE) {
            ramp = 0;
            continue;
        }

        // Ambil paket telemetri terbaru dari queue
        epb_telemetry_t pkt;
        if (xQueueReceive(epbSensorQueue, &pkt, 0) != pdTRUE) continue;

        if (xSemaphoreTake(safetyMutex, pdMS_TO_TICKS(1)) != pdTRUE) continue;
        epbTelemetry = pkt;

        uint32_t now = (uint32_t)millis();

        // ── Hard Brake Detection → Hazard ──
        if (now - prevSpeedTs >= 100) {
            float decel = prevSpeed - pkt.speed_kmh;
            if (decel >= HARD_BRAKE_DECEL_THRESHOLD &&
                prevSpeed >= HARD_BRAKE_MIN_SPEED) {
                g_hazard_active   = true;
                g_hazard_until_ms = now + HAZARD_DURATION_MS;
                Serial.printf("[EPB] Hard brake! decel=%.1f km/h\n", decel);
            }
            prevSpeed   = pkt.speed_kmh;
            prevSpeedTs = now;
        }

        // ── Baca input MCP23017 ──
        bool ignition = false, brakeSW = false, limitUp = false, limitDn = false;
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            ignition = (mcp.digitalRead(MCP_IGNITION) == HIGH);
            brakeSW  = (mcp.digitalRead(MCP_BRAKE_SW) == LOW);   // active LOW
            limitUp  = (mcp.digitalRead(MCP_LIMIT_UP) == LOW);   // active LOW
            limitDn  = (mcp.digitalRead(MCP_LIMIT_DN) == LOW);   // active LOW
            xSemaphoreGive(i2cMutex);
        }
        bool manualBtn = (digitalRead(PIN_EPB_BTN) == LOW);

        // ── Auto Engage / Release Logic ──
        bool autoEngage  = (!ignition && pkt.speed_kmh < 3.0f && brakeSW);
        bool autoRelease = ( ignition &&
                            (pkt.speed_kmh > 5.0f ||
                             pkt.tps_pct   > 10.0f ||
                             manualBtn));

        // ── Hill Start Assist (HSA) ──
        float pitch = fabsf(pkt.pitch_deg);
        bool onHill = (pitch >= HSA_PITCH_THRESHOLD);

        if (ignition && onHill &&
            pkt.speed_kmh < HSA_ENGAGE_SPEED && !g_hsa_active) {
            g_hsa_active     = true;
            g_hsa_engage_ms  = now;
            Serial.printf("[EPB] HSA engaged pitch=%.1f°\n", pkt.pitch_deg);
        }
        if (g_hsa_active) {
            bool hsaRelease = (pkt.tps_pct > HSA_RELEASE_TPS) ||
                               manualBtn || !onHill ||
                              (now - g_hsa_engage_ms >= HSA_HOLD_TIMEOUT_MS);
            if (hsaRelease) {
                g_hsa_active = false;
                Serial.println("[EPB] HSA released");
            } else {
                // HSA override: paksa engage, blokir release
                autoRelease = false;
                autoEngage  = true;
            }
        }

        // ── Drive motor ──
        if      (autoEngage  && !limitUp) epbSetMotor(true,  false, ramp);
        else if (autoRelease && !limitDn) epbSetMotor(false, true,  ramp);
        else                              epbSetMotor(false, false, ramp);

        // ── Update status ──
        epbTelemetry.epb_engaged = limitUp;
        if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            mcp.digitalWrite(MCP_EPB_STATUS, limitUp ? HIGH : LOW);
            xSemaphoreGive(i2cMutex);
        }
        currentEPBState = EPB_STATE_NORMAL;
        xSemaphoreGive(safetyMutex);
    }
}

// ================================================================
// ULTRASONIC TASK — Core 0, Priority 1
// Blind spot monitor 4 sensor, median filter, LED + buzzer
// ================================================================
void ultrasonicTask(void* param) {
    (void)param;

    int      sensorIdx = 0;
    uint32_t prevMeasure = 0;
    uint32_t prevBlink   = 0;
    uint32_t blinkInterval = 1000;
    bool     blinkState    = true;

    // Tunggu kalibrasi selesai
    while (!usCalibrated) vTaskDelay(pdMS_TO_TICKS(100));
    Serial.println("[US] Kalibrasi selesai, mulai monitoring");

    while (1) {
        uint32_t now = millis();

        // Ukur satu sensor per 50ms (round-robin 4 sensor)
        if (now - prevMeasure >= 50) {
            prevMeasure = now;
            int raw = usGetSmoothed(sensorIdx);
            usDistance[sensorIdx] = constrain(
                raw - usCalibOffset[sensorIdx],
                US_MIN_DIST, US_MAX_DIST);
            sensorIdx = (sensorIdx + 1) % US_SENSOR_COUNT;
        }

        // Cari jarak minimum dari semua sensor
        int minDist = usDistance[0];
        for (int i = 1; i < US_SENSOR_COUNT; i++)
            if (usDistance[i] < minDist) minDist = usDistance[i];

        // Hitung interval blink berdasarkan jarak
        blinkInterval = (minDist > 200) ? 2000 :
                        (minDist > 100) ? 1000 :
                        (minDist > 50)  ?  300 :
                        (minDist > 30)  ?  100 : 0;

        // Blink state update
        if (blinkInterval > 0) {
            if (now - prevBlink >= blinkInterval) {
                prevBlink  = now;
                blinkState = !blinkState;
            }
        } else {
            blinkState = true;  // always on jika < 30cm
        }

        usUpdateIndicators(minDist, blinkState);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ================================================================
// OBD2 + HVAC TASK — Core 0, Priority 2
// Polling OBD2 PID secara round-robin
// Parse frame HVAC dari CAN bus
// Kirim perintah HVAC jika ada command pending
// Update trip odometer tiap 100ms
// ================================================================
void taskOBD2(void* param) {
    (void)param;

    int      pidIdx        = 0;
    uint32_t lastTrip      = millis();
    uint32_t lastHvacCmd   = 0;
    uint32_t lastTripUpdate = millis();

    esp_task_wdt_add(NULL);
    vTaskDelay(pdMS_TO_TICKS(3000));  // tunggu sistem stabil

    for (;;) {
        esp_task_wdt_reset();
        uint32_t now = millis();

        // ── Update trip odometer tiap 100ms ──
        if (now - lastTripUpdate >= 100) {
            float dt_s = (now - lastTripUpdate) / 1000.0f;
            if (xSemaphoreTake(obdMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                vd.session_s  = now / 1000;
                vd.trip_km   += vd.speed_kph / 3600.0f * dt_s;
                xSemaphoreGive(obdMutex);
            }
            lastTripUpdate = now;
        }

        // ── Kirim HVAC command jika pending ──
        bool pendingHvac = false;
        if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            pendingHvac = hvacCmdPending;
            xSemaphoreGive(hvacMutex);
        }
        if (pendingHvac && twaiReady &&
            (now - lastHvacCmd >= HVAC_CMD_INTERVAL_MS)) {
            HVACData cmd;
            if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                cmd = hvacData;
                hvacCmdPending = false;
                xSemaphoreGive(hvacMutex);
            }
            if (sendHVACCommand(cmd))
                Serial.printf("[HVAC] CMD sent: ac=%d fan=%d tl=%.1f tr=%.1f\n",
                              cmd.ac_on, cmd.fan_speed,
                              cmd.set_temp_l, cmd.set_temp_r);
            lastHvacCmd = now;
        }

        // ── OBD2 polling: kirim request PID ──
        if (twaiReady && obd2Send(PID_TABLE[pidIdx])) {
            twai_message_t rx;
            uint32_t t0     = millis();
            bool     gotOBD = false;

            // Tunggu response, sambil sniff HVAC frame
            while (millis() - t0 < OBD2_TIMEOUT_MS) {
                if (twai_receive(&rx, pdMS_TO_TICKS(5)) == ESP_OK) {
                    if (rx.identifier == HVAC_STATUS_ID) {
                        // Frame HVAC masuk bersamaan — parse langsung
                        parseHVACFrame(rx);
                    } else if (rx.identifier == OBD2_RX_ID &&
                               rx.data[1] == (OBD2_MODE_LIVE + OBD2_RESP_OFF) &&
                               rx.data[2] == PID_TABLE[pidIdx]) {
                        parsePid(PID_TABLE[pidIdx], rx.data);
                        gotOBD = true;
                        break;
                    }
                }
            }

            if (gotOBD) {
                if (xSemaphoreTake(obdMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    vd.obd_connected = true;
                    lastObdOkMs      = millis();
                    xSemaphoreGive(obdMutex);
                }
            }
        }

        // ── OBD timeout check ──
        if (now - lastObdOkMs > 5000) {
            if (xSemaphoreTake(obdMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                vd.obd_connected = false;
                xSemaphoreGive(obdMutex);
            }
        }

        // ── HVAC data timeout ──
        if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            if (hvacData.valid &&
                (now - hvacData.rx_ms > HVAC_TIMEOUT_MS)) {
                hvacData.valid   = false;
                hvacData.comp_on = false;
            }
            xSemaphoreGive(hvacMutex);
        }

        // Next PID round-robin
        pidIdx = (pidIdx + 1) % PID_COUNT;
        vTaskDelay(pdMS_TO_TICKS(OBD2_PID_GAP_MS));
    }
}

// ================================================================
// TPMS TASK — Core 0, Priority 1
// Parse serial2 TPMS packet tiap 200ms
// ================================================================
void taskTPMS(void* param) {
    (void)param;

    while (1) {
        if (xSemaphoreTake(tpmsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            readTPMS();
            xSemaphoreGive(tpmsMutex);
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}
