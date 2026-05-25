/* ================================================================
   BLE_HANDLER.CPP
   Toyota Fortuner AutoSys v1.0
   BLE server, command parser dari dashboard, JSON notify
   ================================================================ */

#include "ble_handler.h"
#include "globals.h"
#include "config.h"
#include "motors.h"
#include <NimBLEDevice.h>
#include <esp_arduino_version.h>

// ================================================================
// BLE SERVER CALLBACKS (connect / disconnect)
// ================================================================
class BLEServerCB : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer* s, NimBLEConnInfo& ci) override {
        bleConnected = true;
        digitalWrite(PIN_LED_STATUS, LOW);     // LED mati = connected
        // Update connection params: interval 7.5ms, latency 0, timeout 2s
        s->updateConnParams(ci.getConnHandle(), 6, 6, 0, 200);
        Serial.println("[BLE] Client connected");
    }
    void onDisconnect(NimBLEServer* s, NimBLEConnInfo& ci, int reason) override {
        bleConnected = false;
        digitalWrite(PIN_LED_STATUS, HIGH);    // LED nyala = disconnected
        NimBLEDevice::startAdvertising();
        Serial.printf("[BLE] Disconnected, reason=%d, advertising...\n", reason);
    }
};

// ================================================================
// BLE COMMAND CALLBACK (terima perintah dari dashboard HTML)
// ================================================================
class BLECmdCB : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic* pC, NimBLEConnInfo& ci) override {
        const uint8_t* val = pC->getValue().data();
        size_t len         = pC->getValue().length();

        // ── EMERGENCY: matikan semua motor ──
        if (len == 4 && memcmp(val, "EMRG", 4) == 0) {
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
            ledcWrite(PIN_EPB_R_PWM, 0); ledcWrite(PIN_EPB_L_PWM, 0);
            ledcWrite(PIN_HL_RPWM,   0); ledcWrite(PIN_HL_LPWM,   0);
#else
            ledcWrite(EPB_R_CH, 0); ledcWrite(EPB_L_CH, 0);
            ledcWrite(HL_RPWM_CH, 0); ledcWrite(HL_LPWM_CH, 0);
#endif
            digitalWrite(PIN_EPB_R_EN, LOW); digitalWrite(PIN_EPB_L_EN, LOW);
            if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                mcp.digitalWrite(MCP_EPB_EMRG, LOW);
                mcp.digitalWrite(MCP_EPB_ERROR, HIGH);
                xSemaphoreGive(i2cMutex);
            }
            currentEPBState = EPB_STATE_FAILSAFE;
            hlSystemFault   = true;
            Serial.println("[BLE] EMERGENCY triggered!");
        }

        // ── RESET: keluar dari failsafe ──
        else if (len == 5 && memcmp(val, "RESET", 5) == 0) {
            if (currentEPBState == EPB_STATE_FAILSAFE) {
                currentEPBState = EPB_STATE_NORMAL;
                hlSystemFault   = false;
                if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                    mcp.digitalWrite(MCP_EPB_EMRG,  HIGH);
                    mcp.digitalWrite(MCP_EPB_ERROR,  LOW);
                    xSemaphoreGive(i2cMutex);
                }
                Serial.println("[BLE] System RESET from failsafe");
            }
        }

        // ── CAL: simpan wheel circumference ke NVS ──
        else if (len == 5 && memcmp(val, "CAL17", 5) == 0) {
            prefs.begin("epb", false);
            prefs.putFloat("wheel_circ", EPB_WHEEL_CIRC_MM);
            prefs.end();
            Serial.printf("[BLE] CAL: wheel_circ=%.1fmm saved\n", EPB_WHEEL_CIRC_MM);
        }

        // ── AC POWER ON ──
        else if (len == 3 && memcmp(val, "AC1", 3) == 0) {
            if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                hvacData.ac_on = true;
                if (hvacData.fan_speed == 0) hvacData.fan_speed = 2;
                hvacCmdPending = true;
                xSemaphoreGive(hvacMutex);
            }
        }

        // ── AC POWER OFF ──
        else if (len == 3 && memcmp(val, "AC0", 3) == 0) {
            if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                hvacData.ac_on = false;
                hvacCmdPending = true;
                xSemaphoreGive(hvacMutex);
            }
        }

        // ── TEMP DRIVER (TPL:xx.x) ──
        else if (len >= 6 && memcmp(val, "TPL:", 4) == 0) {
            float t = atof((const char*)val + 4);
            if (t >= HVAC_TEMP_MIN && t <= HVAC_TEMP_MAX) {
                if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                    hvacData.set_temp_l = t;
                    hvacCmdPending = true;
                    xSemaphoreGive(hvacMutex);
                }
            }
        }

        // ── TEMP PASSENGER (TPR:xx.x) ──
        else if (len >= 6 && memcmp(val, "TPR:", 4) == 0) {
            float t = atof((const char*)val + 4);
            if (t >= HVAC_TEMP_MIN && t <= HVAC_TEMP_MAX) {
                if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                    hvacData.set_temp_r = t;
                    hvacCmdPending = true;
                    xSemaphoreGive(hvacMutex);
                }
            }
        }

        // ── FAN SPEED (FN:x) ──
        else if (len >= 4 && memcmp(val, "FN:", 3) == 0) {
            uint8_t f = val[3] - '0';
            if (f <= HVAC_FAN_MAX) {
                if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                    hvacData.fan_speed = f;
                    if (f == 0) hvacData.ac_on = false;
                    hvacCmdPending = true;
                    xSemaphoreGive(hvacMutex);
                }
            }
        }

        // ── AIR MODE (MD:x) ──
        else if (len >= 4 && memcmp(val, "MD:", 3) == 0) {
            uint8_t m = val[3] - '0';
            if (m <= 4) {
                if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                    hvacData.mode  = m;
                    hvacCmdPending = true;
                    xSemaphoreGive(hvacMutex);
                }
            }
        }

        // ── REAR DEFROST ON/OFF ──
        else if (len == 3 && memcmp(val, "RD1", 3) == 0) {
            if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                hvacData.rear_def = true; hvacCmdPending = true; xSemaphoreGive(hvacMutex);
            }
        }
        else if (len == 3 && memcmp(val, "RD0", 3) == 0) {
            if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                hvacData.rear_def = false; hvacCmdPending = true; xSemaphoreGive(hvacMutex);
            }
        }

        // ── RECIRCULATION ON/OFF ──
        else if (len == 3 && memcmp(val, "RC1", 3) == 0) {
            if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                hvacData.recirc = true; hvacCmdPending = true; xSemaphoreGive(hvacMutex);
            }
        }
        else if (len == 3 && memcmp(val, "RC0", 3) == 0) {
            if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                hvacData.recirc = false; hvacCmdPending = true; xSemaphoreGive(hvacMutex);
            }
        }

        else {
            Serial.printf("[BLE] Unknown command (len=%d)\n", len);
        }
    }
};

// ================================================================
// INIT BLE
// ================================================================
void initBLE() {
    NimBLEDevice::init(BLE_DEVICE_NAME);
    NimBLEDevice::setMTU(247);

    pServer = NimBLEDevice::createServer();
    pServer->setCallbacks(new BLEServerCB());

    NimBLEService* svc = pServer->createService(BLE_SVC_UUID);

    // OBD2 notify characteristic
    pOBDChar = svc->createCharacteristic(BLE_CHAR_OBD_UUID, NIMBLE_PROPERTY::NOTIFY);

    // SYS notify characteristic
    pSysChar = svc->createCharacteristic(BLE_CHAR_SYS_UUID, NIMBLE_PROPERTY::NOTIFY);

    // CMD write characteristic (perintah dari dashboard)
    NimBLECharacteristic* pCmd = svc->createCharacteristic(
        BLE_CHAR_CMD_UUID, NIMBLE_PROPERTY::WRITE);
    if (pCmd) pCmd->setCallbacks(new BLECmdCB());

    svc->start();
    NimBLEDevice::getAdvertising()->addServiceUUID(BLE_SVC_UUID);
    NimBLEDevice::startAdvertising();
    Serial.printf("[BLE] Advertising as \"%s\"\n", BLE_DEVICE_NAME);
}

// ================================================================
// TASK BLE — notify OBD & SYS ke dashboard secara periodik
// ================================================================
void taskBLE(void* param) {
    (void)param;

    char     obdBuf[290];
    char     sysBuf[440];
    VehicleData lv;
    uint32_t lobd = 0, lsys = 0;

    for (;;) {
        if (!bleConnected) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }
        uint32_t now = (uint32_t)millis();

        // ── OBD JSON Notify ──
        if (now - lobd >= BLE_NOTIFY_OBD_MS) {
            lobd = now;
            if (xSemaphoreTake(obdMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                lv = vd;
                xSemaphoreGive(obdMutex);
            }
            // JSON: field "dp" = smoke_pct (bukan DPF — 2KD-FTV no DPF)
            snprintf(obdBuf, sizeof(obdBuf),
                "{\"s\":%u,\"r\":%u,\"c\":%d,\"o\":%d,\"i\":%d,\"l\":%u,"
                "\"t\":%u,\"a\":%u,\"m\":%u,\"bt\":%.2f,\"mf\":%.1f,"
                "\"f\":%u,\"fr\":%.1f,\"bv\":%.1f,\"tq\":%u,\"tr\":%u,"
                "\"eg\":%d,\"dp\":%.1f,\"g\":%u,\"ml\":%d,\"dc\":%u,"
                "\"rt\":%lu,\"ss\":%lu,\"av\":%u,\"tk\":%.1f,\"ok\":%d}",
                lv.speed_kph, lv.rpm, lv.coolant_c, lv.oil_c, lv.iat_c,
                lv.eng_load,  lv.throttle, lv.accel_ped, lv.map_kpa,
                (double)lv.boost_bar, (double)lv.maf_gs, lv.fuel_pct,
                (double)lv.fuel_lph,  (double)lv.batt_v,
                lv.torque_nm, lv.torque_ref, lv.egt_c,
                (double)lv.smoke_pct, lv.gear_est,
                (int)lv.mil_on, lv.dtc_count,
                (unsigned long)lv.runtime_s, (unsigned long)lv.session_s,
                (uint16_t)lv.avg_spd, (double)lv.trip_km, (int)lv.obd_connected
            );
            if (pOBDChar) {
                pOBDChar->setValue((uint8_t*)obdBuf, strlen(obdBuf));
                pOBDChar->notify();
            }
        }

        // ── SYS JSON Notify ──
        if (now - lsys >= BLE_NOTIFY_SYS_MS) {
            lsys = now;

            float pt = 0, rl = 0;
            if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(3)) == pdTRUE) {
                pt = imuData.pitch_deg;
                rl = imuData.roll_deg;
                xSemaphoreGive(i2cMutex);
            }

            char crc[10];
            snprintf(crc, sizeof(crc), "0x%04X", (unsigned int)epbTelemetry.crc16);

            int ltp_psi[4], ltp_temp[4];
            if (xSemaphoreTake(tpmsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                for (int i = 0; i < 4; i++) {
                    ltp_psi[i]  = tp_psi[i];
                    ltp_temp[i] = tp_temp[i];
                }
                xSemaphoreGive(tpmsMutex);
            }

            HVACData lhvac;
            if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                lhvac = hvacData;
                xSemaphoreGive(hvacMutex);
            }

            snprintf(sysBuf, sizeof(sysBuf),
                "{\"spd\":%.1f,\"pt\":%.2f,\"rl\":%.2f,\"ep\":%d,\"hs\":%d,"
                "\"hz\":%d,\"st\":%d,\"cur\":%.2f,\"ht\":%.1f,\"et\":%.1f,"
                "\"rd\":%d,\"ry\":%d,\"lx\":%d,"
                "\"u0\":%d,\"u1\":%d,\"u2\":%d,\"u3\":%d,\"crc\":\"%s\","
                "\"tp\":[%d,%d,%d,%d],\"tt\":[%d,%d,%d,%d],"
                "\"aon\":%d,\"aco\":%d,\"atl\":%.1f,\"atr\":%.1f,"
                "\"afn\":%d,\"amd\":%d,\"ard\":%d,\"arc\":%d,\"av\":%d}",
                (double)g_speed_kmh, (double)pt, (double)rl,
                (int)epbTelemetry.epb_engaged, (int)g_hsa_active, (int)g_hazard_active,
                (int)currentEPBState, (double)epbTelemetry.motor_current_a,
                (double)g_hl_temp, (double)g_epb_temp,
                0 /* road type dari hlRoad.type — lihat tasks.cpp */,
                (int)hlRelayActive, (int)hlFastLux,
                usDistance[0], usDistance[1], usDistance[2], usDistance[3], crc,
                ltp_psi[0], ltp_psi[1], ltp_psi[2], ltp_psi[3],
                ltp_temp[0], ltp_temp[1], ltp_temp[2], ltp_temp[3],
                (int)lhvac.ac_on, (int)lhvac.comp_on,
                (double)lhvac.set_temp_l, (double)lhvac.set_temp_r,
                (int)lhvac.fan_speed, (int)lhvac.mode,
                (int)lhvac.rear_def, (int)lhvac.recirc, (int)lhvac.valid
            );
            if (pSysChar) {
                pSysChar->setValue((uint8_t*)sysBuf, strlen(sysBuf));
                pSysChar->notify();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
