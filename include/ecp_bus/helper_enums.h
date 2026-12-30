// Copyright (C) 2020 Alain Turbide
// Copyright (C) 2025-2026 Tim Pletcher
//
// This file is part of honeywell-ecp-bus, taken from esphome-vistaECP-idf and derived from esphome-vistaECP
// (https://github.com/Dilbert66/esphome-vistaECP).
//
// Licensed under the GNU Lesser General Public License v2.1.
// See COPYING.LESSER in the project root for details.

#pragma once

#include <cstdint>

enum class PacketType : uint8_t {
  UNSPECIFIED = 0x00,
  LEGACY_PROTOCOL = 0xDD,
  CHKSUM_FAIL = 0xCF,
  AUI = 0xF2,
  KEYPAD_ACK = 0xF6,
  // Not a bus header: marks the panel's echo of our keypad sequence byte,
  // queued by dispatch_f6 so the dispatcher can advance that keypad's
  // sequence.  Kept apart from KEYPAD_ACK (the F6 poll itself), whose
  // payload[0] is the 0xF6 header, not an echo.
  KEYPAD_ECHO = 0xE6,
  // Not a bus header: a run of bytes from the panel that matched no frame type,
  // one packet per run.  A run starting 9E or 98 is an FB or FA poll whose
  // 2400-baud first byte was read at 4800.
  UNRECOGNIZED = 0xEE,
  KEYPAD = 0xF7,
  STATUS_TABLE = 0xF8,  // F8 status table pushed to the device at address 25
  LONG_RANGE_RADIO = 0xF9,
  EXPANDER = 0xFA,
  RF_RECEIVER = 0xFB,
  ZONE_PROGRAMMING = 0xFE  // sent when a hardwired zone is added or deleted in zone programming
};
