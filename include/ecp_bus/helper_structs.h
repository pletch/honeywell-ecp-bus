// Copyright (C) 2020 Alain Turbide
// Copyright (C) 2025-2026 Tim Pletcher
//
// This file is part of honeywell-ecp-bus, taken from esphome-vistaECP-idf and derived from esphome-vistaECP
// (https://github.com/Dilbert66/esphome-vistaECP).
//
// Licensed under the GNU Lesser General Public License v2.1.
// See COPYING.LESSER in the project root for details.

#pragma once

#include <string>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "helper_enums.h"

// Every member has a default: 'size' is used as a copy length, so it must never be indeterminate.
struct ReceivedPacket {
  int type{0};  // 0 = yellow wire, 1 = green wire
  int source{0};
  // Longer than the 48 bytes of an F7: the panel's "User Code Error: Keys 0-9 Locked" for a touchscreen is an F2 of 51.
  char payload[64]{};
  int size{0};
};

struct SendPacket {
  int type{-1};  // 0 = hex, 1 = text, 2 = no_ack_expected
  char payload[24]{};
  int keypadaddress{0};
  int size{0};
  char sequence{0};
};

struct GpioTaskArgs {
  TaskHandle_t task_handle;
  int pin;
};

struct DeviceMsg {
  uint8_t address{255};
  uint32_t source{0};  // either zone number or RF serial
  uint8_t msg{0};
  int64_t time{0};
};

// A sensor message decoded by the CC1101 receiver, for the direct path that publishes a zone without waiting for the
// panel.
struct RfDirectMsg {
  uint32_t serial;     // 20-bit Honeywell sensor serial number
  uint8_t ecp_status;  // status byte: loop bits [7,6,5,4], heartbeat [2], lowbat [0]
  int8_t rssi;         // CC1101 RSSI at time of decode (dBm); 0 if unavailable
};

struct StatusFlags {
  uint8_t beeps{0};
  bool armed_stay{false};
  bool armed_away{false};
  bool night{false};
  bool instant{false};
  bool chime{false};
  bool ac_power{false};
  bool ready{false};
  bool program_mode{false};
  bool zone_bypass{false};
  bool zone_alarm{false};
  bool alarm{false};
  bool check{false};
  bool system_flag{false};
  bool low_battery{false};
  bool system_trouble{false};
  bool fire{false};
  bool fire_zone{false};
  bool backlight{false};
  bool armed{false};
  bool away{false};
  bool bypass{false};
  bool in_alarm{false};
  bool fault{false};
  bool panicAlarm{false};
  char keypad[4]{};
  uint8_t partition{0};
  int zone{0};
  char prompt1[32]{0};
  char prompt2[32]{0};
  char promptPos{0};
};

struct EmulatedRFReceiver {
  uint8_t address{0};
};
