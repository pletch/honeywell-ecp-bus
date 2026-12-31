// Copyright (C) 2020 Alain Turbide
// Copyright (C) 2025-2026 Tim Pletcher
//
// This file is part of honeywell-ecp-bus, taken from esphome-vistaECP-idf and derived from esphome-vistaECP
// (https://github.com/Dilbert66/esphome-vistaECP).
//
// Licensed under the GNU Lesser General Public License v2.1.
// See COPYING.LESSER in the project root for details.

#pragma once

inline constexpr uint8_t K_BIT_MASK_BYTE1_BEEP = 0x07;
inline constexpr uint8_t K_BIT_MASK_BYTE1_NIGHT = 0x10;

inline constexpr uint8_t K_BIT_MASK_BYTE2_ARMED_STAY = 0x80;
inline constexpr uint8_t K_BIT_MASK_BYTE2_LOW_BAT = 0x40;
inline constexpr uint8_t K_BIT_MASK_BYTE2_ALARM_ZONE = 0x20;  // displayed zone is a fire zone in alarm
inline constexpr uint8_t K_BIT_MASK_BYTE2_READY = 0x10;
inline constexpr uint8_t K_BIT_MASK_BYTE2_UNKNOWN = 0x08;
inline constexpr uint8_t K_BIT_MASK_BYTE2_SYSTEM_FLAG = 0x04;
inline constexpr uint8_t K_BIT_MASK_BYTE2_CHECK_FLAG = 0x02;
inline constexpr uint8_t K_BIT_MASK_BYTE2_FIRE = 0x01;

inline constexpr uint8_t K_BIT_MASK_BYTE3_INSTANT = 0x80;
inline constexpr uint8_t K_BIT_MASK_BYTE3_PROGRAM = 0x40;
inline constexpr uint8_t K_BIT_MASK_BYTE3_CHIME_MODE = 0x20;
inline constexpr uint8_t K_BIT_MASK_BYTE3_BYPASS = 0x10;
inline constexpr uint8_t K_BIT_MASK_BYTE3_AC_POWER = 0x08;
inline constexpr uint8_t K_BIT_MASK_BYTE3_ARMED_AWAY = 0x04;
inline constexpr uint8_t K_BIT_MASK_BYTE3_ZONE_ALARM = 0x02;
inline constexpr uint8_t K_BIT_MASK_BYTE3_IN_ALARM = 0x01;

inline constexpr uint8_t K_F6_ACK_MESSAGE_LENGTH = 4;
inline constexpr uint8_t K_F7_MESSAGE_LENGTH = 48;
inline constexpr uint8_t K_F9_MESSAGE_LENGTH = 12;
inline constexpr uint8_t K_F9_EXT_MESSAGE_LENGTH = 8;
inline constexpr uint8_t K_RF_ZONE_MESSAGE_LENGTH = 7;
inline constexpr uint8_t K_FA_MESSAGE_LENGTH = 6;         // up to 2 more; see fa_extra_bytes()
inline constexpr uint8_t K_FA_LEGACY_MESSAGE_LENGTH = 5;  // 6 with a data byte
// Zone report from a physical expander: address, 3 body bytes, checksum.
inline constexpr uint8_t K_FA_EXT_ZONE_MESSAGE_LENGTH = 5;
inline constexpr uint8_t K_FB_MESSAGE_LENGTH = 5;

inline constexpr uint8_t K_RX_BUF_SIZE = 128;
inline constexpr uint16_t K_UART_RX_TX_TASK_STACK_SIZE = 4096;
inline constexpr uint16_t K_UART_MONITOR_TASK_STACK_SIZE = 3072;
inline constexpr uint8_t K_UART_DELAY = 15;

// Wait for the panel's echo of an LRR or RIS reply, per byte; it blocks rx_tx_task.  The echo came about 24 ms after
// an F9 status request and 23-31 ms after a zero-length frame.  The next frame follows after 100 ms or more, so the
// wait must stay well short of that.
inline constexpr uint8_t K_F9_ECHO_WAIT_MS = 30;
inline constexpr uint8_t K_F9_STATUS_REQUEST = 0x53;  // body type of the F9 frame the panel echoes
inline constexpr uint8_t K_ZERO_LEN_ECHO_WAIT_MS = 50;

// Unrecognized bytes closer together than this count as one run.  Bytes of a
// frame are 2.5 ms apart; the panel's frames are 60 ms or more apart.
inline constexpr int64_t K_UNRECOGNIZED_GAP_US = 20'000;

// Wait for the panel's echo after an F6 poll of another device, from the end of the poll.  It follows the device's
// reply: 32-36 ms for a 9-byte reply, 47-48 ms for 14 bytes, 69-73 ms for 24.
inline constexpr uint8_t K_F6_ECHO_WAIT_MS = 100;

// Event queue depth of the primary UART, which bounds how long rx_tx_task may be busy elsewhere.  Each byte posts an
// event, and once the queue is full the driver drops events silently, which cuts frames short.  At 2.5 ms a byte, 48
// events cover about 120 ms.
inline constexpr uint8_t K_UART_EVENT_QUEUE_DEPTH = 48;

// How long monitor_rx_task waits to hear of a poll.  Longer than the gap between polls on an active bus, so a timeout
// means nothing is in flight.  That is the safe moment to flush leftover bytes, and lets the task see a stop request.
inline constexpr uint32_t K_MONITOR_SYNC_NOTIFY_WAIT_MS = 500;

// The reply follows its poll immediately and is usually buffered before this
// task is woken, so the read itself needs only a short grace period.
inline constexpr uint32_t K_MONITOR_SYNC_READ_WAIT_MS = 20;

// How many green-wire bytes the F8, F9 and FB handlers read while looking for a reply.  Other devices' address marks
// land in the monitor's buffer too, up to three bytes each (FF FF FD for address 25), and are never a valid reply
// start.
inline constexpr uint8_t K_MONITOR_SYNC_MAX_SKIP = 5;

// More bytes follow the LRR's one-byte answer to a zero-length F9: at least four, meaning unknown.  dispatch_ext_f9()
// waits this long for the first, then K_UART_DELAY between bytes.
inline constexpr int K_LRR_ZERO_LEN_TAIL_FIRST_MS = 100;
inline constexpr int K_LRR_ZERO_LEN_TAIL_MAX_BYTES = 12;

// Limits for dispatch_ext_f6(): bytes skipped while looking for the reply, and the longest length taken as real.
// Real lengths run 02-16 hex.
inline constexpr uint8_t K_MONITOR_F6_SYNC_MAX_SKIP = 10;
inline constexpr uint8_t K_F6_REPLY_MAX_LEN = 40;

inline constexpr uint16_t K_PULSE_CYCLE_PERIOD =
    550;  // maximum period of long low pulse cycle on yellow wire in ms. sets maximum delay of rx_tx_task looping.
          // Vista-20p pulse cycle is 330 ms but older panel such as 4140XMPT2 cycle is 525 ms.

// ECP-bus baud rates.  Standard ECP framing is 4800 8E2; the 2400 rate is used
// for SE-series legacy packets and for 2400-baud FA/FB expander transmissions.
inline constexpr uint32_t K_ECP_BAUD_STANDARD = 4800;
inline constexpr uint32_t K_ECP_BAUD_LEGACY = 2400;

// Timeout between a mark_pulse and the expected F6 ACK from the panel.
inline constexpr int64_t K_PULSE_ACK_TIMEOUT_US = 1'200'000;  // 1.2 s

// Mark before a poll whose first byte is sent at 2400 baud: the panel holds yellow low for about 6 ms.
inline constexpr int64_t K_BAUD_SWITCH_MARK_MIN_US = 5'700;
inline constexpr int64_t K_BAUD_SWITCH_MARK_MAX_US = 6'300;

// Wait for the 2400-baud byte after that mark.  It is in about 11.5 ms after the mark ends, and the wait starts about
// 2 ms after it.
inline constexpr uint8_t K_PREAMBLE_WAIT_MS = 15;

// SE: a key may be sent in the low period that follows a high time below the first limit or above the second.
inline constexpr int64_t K_SE_WRITE_WINDOW_BELOW_US = 60'000;
inline constexpr int64_t K_SE_WRITE_WINDOW_ABOVE_US = 150'000;

// SE: what the main task tells the monitor task about a break, so that it can read the keypads, which send at 2400
// baud 5N1 in the low period after it.  Polls use other values, with the header in the upper bytes.
inline constexpr uint32_t K_SE_NOTIFY_BREAK = 0x11 << 8;   // break seen: get ready for keypad data
inline constexpr uint32_t K_SE_NOTIFY_LOW = 0x12 << 8;     // low period started: read it
inline constexpr uint32_t K_SE_NOTIFY_CANCEL = 0x13 << 8;  // no low period follows

// How long the monitor task waits for the low period.  Longer than the main
// task's own 535 ms wait for it.
inline constexpr uint32_t K_SE_LOW_WAIT_MS = 600;

// SE: wait for a key's first byte, which is in about 7.7 ms after the low period starts, then for each of its two
// repeats.
inline constexpr uint32_t K_SE_KEY_FIRST_WAIT_MS = 15;
inline constexpr uint32_t K_SE_KEY_NEXT_WAIT_MS = 6;

// --- Runtime tunables ---

// --- FreeRTOS queue depths ---------------------------------------------------
inline constexpr uint16_t K_RECEIVE_QUEUE_DEPTH = 15;     // decoded panel frames awaiting dispatch
inline constexpr uint16_t K_SEND_QUEUE_DEPTH = 8;         // outbound commands awaiting transmission
inline constexpr uint16_t K_DEVICE_MSG_QUEUE_DEPTH = 16;  // pending expander/RF responses for next F1 poll

// How long a message for an emulated device may wait for its poll.  Only a backstop: the queue is served in order, so
// one that can never be delivered (a wrong receiver address, say) would block the rest.  Keep it long.  A bus stall
// of 7.7 s has been seen, and a lost message leaves the panel with a stale zone state until the sensor next
// transmits.
inline constexpr int64_t K_DEVICE_MSG_MAX_WAIT_US = 20LL * 1000 * 1000;
inline constexpr uint16_t K_RF_DIRECT_QUEUE_DEPTH = 8;  // CC1101 → HA fast path

// --- FreeRTOS task stack sizes (bytes) --------------------------------------
// Publishing (and so user automations) runs on the main loop, not these tasks.
inline constexpr uint16_t K_PROCESS_RX_TASK_STACK_SIZE = 4096;  // PacketDispatcher decode
