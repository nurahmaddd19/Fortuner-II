/* ================================================================
   OBD_CAN.H — deklarasi
   Toyota Fortuner AutoSys v1.0
   OBD2 over CAN (TWAI), HVAC CAN parser & transmitter
   ================================================================ */

#pragma once
#include <Arduino.h>
#include <driver/twai.h>

// CAN / TWAI init
bool initTWAI();

// OBD2
bool obd2Send(uint8_t pid);
void parsePid(uint8_t pid, const uint8_t* data);

// HVAC Toyota AN50
void parseHVACFrame(const twai_message_t& msg);
bool sendHVACCommand(const HVACData& cmd);
