/* ================================================================
   OBD_CAN.CPP
   Toyota Fortuner AutoSys v1.0
   OBD2 CAN parser + HVAC Toyota AN50 CAN frame
   ================================================================ */

#include "obd_can.h"
#include "globals.h"
#include "config.h"

// ================================================================
// TWAI (CAN) INIT — 500 kbps ISO 15765
// ================================================================
bool initTWAI() {
    twai_general_config_t gCfg = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)PIN_TWAI_TX, (gpio_num_t)PIN_TWAI_RX, TWAI_MODE_NORMAL);
    twai_timing_config_t  tCfg = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t  fCfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    bool ok = (twai_driver_install(&gCfg, &tCfg, &fCfg) == ESP_OK &&
               twai_start() == ESP_OK);
    Serial.printf("[TWAI] %s — 500kbps ISO15765\n", ok ? "OK" : "FAIL");
    return ok;
}

// ================================================================
// OBD2 — KIRIM REQUEST PID (Mode 01)
// ================================================================
bool obd2Send(uint8_t pid) {
    twai_message_t m = {};
    m.identifier      = OBD2_TX_ID;
    m.data_length_code = 8;
    m.data[0] = 0x02;          // panjang data
    m.data[1] = OBD2_MODE_LIVE;
    m.data[2] = pid;
    return twai_transmit(&m, pdMS_TO_TICKS(10)) == ESP_OK;
}

// ================================================================
// OBD2 — PARSE RESPONSE PID
// Semua PID standard ISO 15031-5 / SAE J1979
// ================================================================
void parsePid(uint8_t pid, const uint8_t* b) {
    if (xSemaphoreTake(obdMutex, pdMS_TO_TICKS(10)) != pdTRUE) return;

    switch (pid) {
        // ── Motion ──
        case 0x0D:
            vd.speed_kph = b[3];
            break;
        case 0x0C:
            vd.rpm = ((uint16_t)b[3] * 256 + b[4]) / 4;
            break;

        // ── Temperatures ──
        case 0x05:
            vd.coolant_c = (int16_t)b[3] - 40;
            break;
        case 0x0F:
            vd.iat_c = (int16_t)b[3] - 40;
            break;
        // Engine Oil Temp (BUKAN ATF!)
        // ATF Toyota A750F butuh Toyota proprietary PID (sniffing diperlukan)
        case 0x5C:
            vd.oil_c = (int16_t)b[3] - 40;
            break;
        // EGT Bank1 Sensor1: formula = (A*256+B)/10 - 40 °C
        case 0x78:
            if (b[3] & 0x01) {
                vd.egt_c = (int16_t)(((uint16_t)b[4] * 256 + b[5]) / 10) - 40;
            }
            break;

        // ── Engine Load & Pedals ──
        case 0x04:
            vd.eng_load  = (uint8_t)(b[3] / 2.55f);
            break;
        case 0x11:
            vd.throttle  = (uint8_t)(b[3] / 2.55f);
            break;
        case 0x49:
            vd.accel_ped = (uint8_t)(b[3] / 2.55f);
            break;

        // ── VNT Boost — Toyota 2KD-FTV ──
        case 0x0B:
            vd.map_kpa   = b[3];
            vd.boost_bar = (vd.map_kpa > 101)
                ? (vd.map_kpa - 101.325f) / 100.0f
                : 0.0f;
            break;

        // ── Air Flow & Fuel ──
        case 0x10:
            vd.maf_gs   = ((uint16_t)b[3] * 256 + b[4]) / 100.0f;
            break;
        case 0x5E:
            vd.fuel_lph = ((uint16_t)b[3] * 256 + b[4]) / 20.0f;
            break;
        case 0x2F:
            vd.fuel_pct = (uint8_t)(b[3] / 2.55f);
            break;

        // ── Electrical ──
        case 0x42:
            vd.batt_v = ((uint16_t)b[3] * 256 + b[4]) / 1000.0f;
            break;

        // ── Torque — 2KD-FTV ref 300 Nm ──
        case 0x62: {
            float ratio   = ((float)b[3] - 125.0f) / 100.0f;
            float tq_nm   = ratio * (float)vd.torque_ref;
            vd.torque_nm  = (uint16_t)(tq_nm > 0 ? tq_nm : 0);
            break;
        }
        case 0x63:
            vd.torque_ref = (uint16_t)b[3] * 256 + b[4];
            break;

        // ── Session ──
        case 0x1F:
            vd.runtime_s = (uint32_t)b[3] * 256 + b[4];
            break;

        // ── Diagnostics ──
        case 0x01:
            vd.mil_on    = (b[3] & 0x80) != 0;
            vd.dtc_count =  b[3] & 0x7F;
            break;

        default: break;
    }

    // ── Gear Estimation — Toyota A750F 5-speed ECT-i ──
    // Rasio: 1st~3.600 | 2nd~2.090 | 3rd~1.488 | 4th~1.000 | 5th~0.705
    // Threshold empiris, sesuaikan setelah test di kendaraan!
    if (vd.speed_kph > 3 && vd.rpm > 400) {
        float r     = (float)vd.rpm / (float)vd.speed_kph;
        vd.gear_est = (r > 100) ? 1 :
                      (r > 62)  ? 2 :
                      (r > 44)  ? 3 :
                      (r > 29)  ? 4 : 5;
    } else if (vd.speed_kph < 2) {
        vd.gear_est = 0;
    }

    // ── Smoke Opacity Heuristic ──
    // 2KD-FTV AN50 TIDAK memiliki DPF fisik.
    // Ini ESTIMASI kepulan berdasarkan kondisi operasi — BUKAN data OBD nyata.
    // Untuk data asap nyata butuh opacimeter eksternal.
    bool highLoad = (vd.eng_load > 70);
    bool lowSpeed = (vd.speed_kph < 40);
    bool highRPM  = (vd.rpm > 3000);
    bool richCond = (vd.maf_gs > 80 && vd.fuel_lph > 8.0f);

    float smokeInc = (highLoad && lowSpeed && highRPM) ? 0.03f :
                      richCond                          ? 0.02f : -0.008f;
    vd.smoke_pct = constrain(vd.smoke_pct + smokeInc, 0.0f, 100.0f);

    // Update running average speed
    vd.sample_n++;
    vd.avg_spd = (vd.avg_spd * (vd.sample_n - 1) + vd.speed_kph) / vd.sample_n;

    xSemaphoreGive(obdMutex);
}

// ================================================================
// HVAC CAN FRAME PARSER — Toyota Fortuner AN50
// ================================================================
// Byte mapping (estimasi, PERLU verifikasi sniffing aktual):
//   Byte 0 bit0=AC | bit1=Compressor | bit2=RearDef | bit3=Recirc
//   Byte 1 = Temp kiri  (step 0.5°C dari HVAC_TEMP_MIN)
//   Byte 2 = Fan speed  (0-7)
//   Byte 3 = Air mode   (0-4)
//   Byte 4 = Temp kanan (step 0.5°C dari HVAC_TEMP_MIN)
void parseHVACFrame(const twai_message_t& msg) {
    if (msg.data_length_code < 4) return;

    HVACData h;
    h.ac_on    = (msg.data[0] >> 0) & 0x01;
    h.comp_on  = (msg.data[0] >> 1) & 0x01;
    h.rear_def = (msg.data[0] >> 2) & 0x01;
    h.recirc   = (msg.data[0] >> 3) & 0x01;

    h.set_temp_l = HVAC_TEMP_MIN + (msg.data[1] & 0x1F) * 0.5f;
    h.set_temp_r = (msg.data_length_code >= 5)
        ? HVAC_TEMP_MIN + (msg.data[4] & 0x1F) * 0.5f
        : h.set_temp_l;

    h.fan_speed = msg.data[2] & 0x07;
    h.mode      = msg.data[3] & 0x07;
    h.valid     = true;
    h.rx_ms     = (uint32_t)millis();

    if (xSemaphoreTake(hvacMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        if (!hvacCmdPending) {
            // Tidak ada perintah pending — update penuh dari CAN
            hvacData = h;
        } else {
            // Ada perintah user pending — update hanya compressor status
            hvacData.comp_on = h.comp_on;
            hvacData.valid   = true;
            hvacData.rx_ms   = h.rx_ms;
        }
        xSemaphoreGive(hvacMutex);
    }
}

// ================================================================
// HVAC COMMAND TRANSMITTER — kirim setting ke ECU AC via CAN
// ================================================================
bool sendHVACCommand(const HVACData& cmd) {
    if (!twaiReady) return false;

    twai_message_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.identifier        = HVAC_CONTROL_ID;
    msg.extd              = 0;
    msg.rtr               = 0;
    msg.data_length_code  = 5;

    // Byte 0: control bits
    msg.data[0] = (cmd.ac_on    ? 0x01 : 0x00)
                | (cmd.comp_on  ? 0x02 : 0x00)
                | (cmd.rear_def ? 0x04 : 0x00)
                | (cmd.recirc   ? 0x08 : 0x00);

    // Byte 1 & 4: temperature (clamp ke valid range)
    float tcl    = constrain(cmd.set_temp_l, HVAC_TEMP_MIN, HVAC_TEMP_MAX);
    float tcr    = constrain(cmd.set_temp_r, HVAC_TEMP_MIN, HVAC_TEMP_MAX);
    msg.data[1]  = (uint8_t)((tcl - HVAC_TEMP_MIN) * 2.0f);
    msg.data[2]  = cmd.fan_speed & 0x07;
    msg.data[3]  = cmd.mode      & 0x07;
    msg.data[4]  = (uint8_t)((tcr - HVAC_TEMP_MIN) * 2.0f);

    return (twai_transmit(&msg, pdMS_TO_TICKS(10)) == ESP_OK);
}
