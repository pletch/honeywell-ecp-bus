// Copyright (C) 2025-2026 Tim Pletcher
//
// This file is part of honeywell-ecp-bus, taken from esphome-vistaECP-idf.
//
// Licensed under the GNU Lesser General Public License v2.1.
// See COPYING.LESSER in the project root for details.

#pragma once

#include <cstdint>

namespace esphome::alarm_panel {

// Zone expander addressing on V20P panels, in one place.
//
// Five expanders, each carrying a block of 8 zones:
//
//   address 7  -> zones  9-16      FA poll address bit 0x02
//   address 8  -> zones 17-24                          0x04
//   address 9  -> zones 25-32                          0x08
//   address 10 -> zones 33-40                          0x10
//   address 11 -> zones 41-48                          0x20
//
// The panel names the expander it polls by a one-hot bit in the FA frame,
// 1 << (address - 6).  Within a block, status bytes carry the first zone at
// bit 7 and the last at bit 0.
//
// An SE panel has a single expander, at address 1 with zones 10-17.  Its replies
// are laid out as on a V20P, so they are decoded here.  Its polls name no
// address, and its emulation is handled where it is used.

inline constexpr uint8_t K_EXPANDER_FIRST_ADDRESS = 7;
inline constexpr uint8_t K_EXPANDER_LAST_ADDRESS = 11;
inline constexpr uint16_t K_EXPANDER_FIRST_ZONE = 9;
inline constexpr uint16_t K_EXPANDER_LAST_ZONE = 48;
inline constexpr uint8_t K_SE_EXPANDER_ADDRESS = 1;
inline constexpr uint16_t K_SE_EXPANDER_FIRST_ZONE = 10;

// V20P expander address carrying a zone, or 0 if no expander carries it.
constexpr uint8_t expander_address_for_zone(uint16_t zone) {
  if (zone < K_EXPANDER_FIRST_ZONE || zone > K_EXPANDER_LAST_ZONE)
    return 0;
  return static_cast<uint8_t>(K_EXPANDER_FIRST_ADDRESS + (zone - K_EXPANDER_FIRST_ZONE) / 8);
}

// First zone of an expander's block, or 0 for an address that is not an
// expander.  Address 1 is the SE expander; a V20P never polls one there.
constexpr uint16_t expander_first_zone(uint8_t address) {
  if (address == K_SE_EXPANDER_ADDRESS)
    return K_SE_EXPANDER_FIRST_ZONE;
  if (address < K_EXPANDER_FIRST_ADDRESS || address > K_EXPANDER_LAST_ADDRESS)
    return 0;
  return static_cast<uint16_t>(K_EXPANDER_FIRST_ZONE + 8 * (address - K_EXPANDER_FIRST_ADDRESS));
}

// Expander address named by the one-hot bit of an FA poll, or 0 if the byte
// names none.
constexpr uint8_t expander_address_from_poll_bit(uint8_t poll_bit) {
  for (uint8_t address = K_EXPANDER_FIRST_ADDRESS; address <= K_EXPANDER_LAST_ADDRESS; address++) {
    if (poll_bit == static_cast<uint8_t>(1u << (address - 6)))
      return address;
  }
  return 0;
}

// --- FA frames from a V20P panel ---
//
//   FA 01 <bit> <seq> <type> [data] <checksum>        address 7-13, bit 1 << (address - 6)
//   FA 01 01 <bit> <seq> <type> [data] <checksum>     address 14-20, bit 1 << (address - 13)
//
// The data byte is there when bit 4 of <seq> is set: 20-25 have none, 30 and 35 have one.  Seen on real panels:
//
//   FA 01 02 20 F7 EC           status poll of address 7
//   FA 01 01 04 25 F1 EA        zone poll of address 15
//   FA 01 02 30 00 02 D1        relay command to address 7, probably a 4229: output 2 off
//   FA 01 01 08 30 F7 00 D5     status poll of address 16 on a VISTA-250BPT
//
// Relay commands have type 00 (set) or 0D (pulse).  Bits 0-3 of the data name the output.  Bit 7 means on and 0D means
// pulse according to esphome-vistaECP; only "off" commands have been seen.  That module answered with one byte, its
// address plus 80 for sequence 30 or plus 40 for 35.
inline constexpr uint8_t K_FA_LONG_ADDRESS = 0x01;
inline constexpr uint8_t K_FA_SEQ_HAS_DATA = 0x10;
inline constexpr uint8_t K_RELAY_SET = 0x00;
inline constexpr uint8_t K_RELAY_PULSE = 0x0D;

constexpr bool is_relay_command(uint8_t type) { return type == K_RELAY_SET || type == K_RELAY_PULSE; }

// Bytes of an FA frame beyond K_FA_MESSAGE_LENGTH.  'p' holds that many, starting with the FA.
template<typename Byte> constexpr int fa_extra_bytes(const Byte *p) {
  const bool long_address = (static_cast<uint8_t>(p[2]) & K_FA_LONG_ADDRESS) != 0;
  const uint8_t seq = static_cast<uint8_t>(long_address ? p[4] : p[3]);
  return (long_address ? 1 : 0) + ((seq & K_FA_SEQ_HAS_DATA) != 0 ? 1 : 0);
}

struct FaPoll {
  uint8_t address;  // 7-20, or 0 if the frame names no device
  uint8_t type;
  bool has_data;
  uint8_t data;
};

// 'p' holds a complete FA frame.
template<typename Byte> constexpr FaPoll decode_fa_poll(const Byte *p) {
  const bool long_address = (static_cast<uint8_t>(p[2]) & K_FA_LONG_ADDRESS) != 0;
  const Byte *q = long_address ? p + 3 : p + 2;  // <bit>
  const uint8_t base = long_address ? 13 : 6;
  uint8_t address = 0;
  for (uint8_t bit = 1; bit <= 7; bit++) {
    if (static_cast<uint8_t>(q[0]) == static_cast<uint8_t>(1u << bit))
      address = static_cast<uint8_t>(base + bit);
  }
  const bool has_data = (static_cast<uint8_t>(q[1]) & K_FA_SEQ_HAS_DATA) != 0;
  return {address, static_cast<uint8_t>(q[2]), has_data, has_data ? static_cast<uint8_t>(q[3]) : uint8_t{0}};
}

// First byte of an expander's answer to an F7 poll: F0, or F4 while the module's own tamper is open.  It does not
// name the expander.
constexpr bool is_expander_status_start(uint8_t value) { return value == 0xF0 || value == 0xF4; }

// A zone's bit within its expander's status bytes: first zone of the block
// at bit 7, last at bit 0.
constexpr uint8_t expander_zone_bit(uint16_t zone) { return static_cast<uint8_t>(0x80u >> ((zone - 1u) & 0x07u)); }

// An expander's answer to an F1 poll: address, sequence byte, body, checksum.
// The high nibble of the sequence byte gives the kind of answer:
//
//   3x  zone report, 5 bytes in all: 07 31 00 E8 E0
//   1x  nothing to report, 3 bytes:  07 14 E5
//   Fx  sent as the panel restarts, 5 bytes: 07 F4 04 00 01
//
// In a zone report, bits 7-5 of the second body byte are the zone's position
// in the block; the last zone reads 0 there and has 1 in the first body byte.
// Bit 3 is an open loop and bit 4 a shorted one.  Neither set is a normal loop.
// Position 9 is the module's own tamper, not a zone.  Frames are from a real
// 4229 and a real 4219 on V20P panels; the same 4219 on an SE panel sent the
// same layout, checksum included.
//
// The status reply to an F7 poll maps shorted zones in its first body byte and
// open ones in its second: F0 34 01 BE 1D is zone 48 shorted, 41 and 43-47 open.
inline constexpr uint8_t K_EXPANDER_ZONE_REPORT = 0x30;
inline constexpr uint8_t K_EXPANDER_SHORT_REPLY = 0x10;
inline constexpr uint8_t K_EXPANDER_LOOP_FAULT = 0x18;

struct ExpanderReport {
  uint16_t zone;  // 0 if the frame reports no zone
  bool open;
};

constexpr ExpanderReport decode_expander_report(uint8_t address, uint8_t sequence, uint8_t b2, uint8_t b3) {
  const uint16_t first_zone = expander_first_zone(address);
  const uint16_t position = static_cast<uint16_t>((b3 >> 5) + (b2 << 3));
  if (first_zone == 0 || (sequence & 0xF0) != K_EXPANDER_ZONE_REPORT || position < 1 || position > 8)
    return {0, false};
  return {static_cast<uint16_t>(first_zone + position - 1), (b3 & K_EXPANDER_LOOP_FAULT) != 0};
}

// The tables above, checked at compile time.
static_assert(expander_address_for_zone(8) == 0 && expander_address_for_zone(9) == 7 &&
                  expander_address_for_zone(16) == 7 && expander_address_for_zone(17) == 8 &&
                  expander_address_for_zone(48) == 11 && expander_address_for_zone(49) == 0,
              "expander zone ranges");
static_assert(expander_first_zone(7) == 9 && expander_first_zone(11) == 41 && expander_first_zone(6) == 0 &&
                  expander_first_zone(12) == 0 && expander_first_zone(1) == 10,
              "expander first zones");
static_assert(expander_address_from_poll_bit(0x02) == 7 && expander_address_from_poll_bit(0x20) == 11 &&
                  expander_address_from_poll_bit(0x01) == 0 && expander_address_from_poll_bit(0x40) == 0 &&
                  expander_address_from_poll_bit(0x06) == 0,
              "expander poll bits");
inline constexpr uint8_t K_TEST_FA_7[] = {0xFA, 0x01, 0x02, 0x20, 0xF7, 0xEC};
inline constexpr uint8_t K_TEST_FA_15[] = {0xFA, 0x01, 0x01, 0x04, 0x25, 0xF1, 0xEA};
inline constexpr uint8_t K_TEST_FA_RELAY[] = {0xFA, 0x01, 0x02, 0x30, 0x00, 0x02, 0xD1};
inline constexpr uint8_t K_TEST_FA_16[] = {0xFA, 0x01, 0x01, 0x08, 0x30, 0xF7, 0x00, 0xD5};
static_assert(fa_extra_bytes(K_TEST_FA_7) == 0 && decode_fa_poll(K_TEST_FA_7).address == 7 &&
                  fa_extra_bytes(K_TEST_FA_15) == 1 && decode_fa_poll(K_TEST_FA_15).address == 15 &&
                  decode_fa_poll(K_TEST_FA_15).type == 0xF1 && fa_extra_bytes(K_TEST_FA_RELAY) == 1 &&
                  decode_fa_poll(K_TEST_FA_RELAY).address == 7 && decode_fa_poll(K_TEST_FA_RELAY).data == 0x02 &&
                  fa_extra_bytes(K_TEST_FA_16) == 2 && decode_fa_poll(K_TEST_FA_16).address == 16,
              "real FA frames");
static_assert(expander_zone_bit(9) == 0x80 && expander_zone_bit(15) == 0x02 && expander_zone_bit(16) == 0x01,
              "expander zone bits");
static_assert(decode_expander_report(7, 0x31, 0x00, 0xE8).zone == 15 &&
                  decode_expander_report(7, 0x31, 0x00, 0xE8).open &&
                  decode_expander_report(7, 0x34, 0x01, 0x08).zone == 16 &&
                  decode_expander_report(7, 0x34, 0x01, 0x08).open &&
                  decode_expander_report(7, 0xF4, 0x04, 0x00).zone == 0,
              "real 4229 frames");
static_assert(
    decode_expander_report(11, 0x31, 0x00, 0x48).zone == 42 && decode_expander_report(11, 0x31, 0x00, 0x48).open &&
        decode_expander_report(11, 0x34, 0x00, 0x40).zone == 42 && !decode_expander_report(11, 0x34, 0x00, 0x40).open &&
        decode_expander_report(11, 0x31, 0x01, 0x08).zone == 48 && decode_expander_report(11, 0x31, 0x01, 0x08).open &&
        decode_expander_report(11, 0x31, 0x01, 0x00).zone == 48 && !decode_expander_report(11, 0x31, 0x01, 0x00).open &&
        decode_expander_report(11, 0x31, 0x01, 0x10).zone == 48 && decode_expander_report(11, 0x31, 0x01, 0x10).open &&
        decode_expander_report(11, 0x31, 0x01, 0x28).zone == 0,
    "real 4219 frames; the last is its module tamper");
static_assert(decode_expander_report(11, 0x35, 0x00, 0x50).zone == 42 &&
                  decode_expander_report(11, 0x35, 0x00, 0x50).open &&
                  !decode_expander_report(11, 0x30, 0x00, 0x40).open &&
                  decode_expander_report(11, 0x30, 0x01, 0x00).zone == 48 &&
                  !decode_expander_report(11, 0x30, 0x01, 0x00).open &&
                  decode_expander_report(7, 0x30, 0x00, 0x00).zone == 0 &&
                  decode_expander_report(2, 0x30, 0x00, 0x50).zone == 0,
              "emulated expander frames, and no zone");
static_assert(decode_expander_report(1, 0x34, 0x00, 0x28).zone == 10 &&
                  decode_expander_report(1, 0x34, 0x00, 0x28).open &&
                  decode_expander_report(1, 0x31, 0x00, 0x20).zone == 10 &&
                  !decode_expander_report(1, 0x31, 0x00, 0x20).open &&
                  decode_expander_report(1, 0x31, 0x01, 0x08).zone == 17 &&
                  decode_expander_report(1, 0x31, 0x01, 0x08).open &&
                  decode_expander_report(1, 0xF1, 0x04, 0x00).zone == 0,
              "real 4219 frames on an SE panel");
static_assert(decode_expander_report(1, 0x30, 0x00, 0x30).zone == 10 &&
                  decode_expander_report(1, 0x30, 0x00, 0x30).open && !decode_expander_report(1, 0x30, 0x00, 0x20).open,
              "emulated SE expander frames");

}  // namespace esphome::alarm_panel
