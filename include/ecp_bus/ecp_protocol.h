// Copyright (C) 2020 Alain Turbide
// Copyright (C) 2025-2026 Tim Pletcher
//
// This file is part of honeywell-ecp-bus, taken from esphome-vistaECP-idf and derived from esphome-vistaECP
// (https://github.com/Dilbert66/esphome-vistaECP).
//
// Licensed under the GNU Lesser General Public License v2.1.
// See COPYING.LESSER in the project root for details.

#pragma once

// Base class for handling the ECP wire format.
//
// The panel is the bus master and polls one address at a time.  A device with something to send first marks its
// address in the addressing window (mark_pulse_()), then sends when the panel polls it with F6.
//
// This class builds and reads the frames.  dispatch_f2() to dispatch_fe() handle what the panel sends on yellow;
// dispatch_ext_f6() to dispatch_ext_fb() handle what other devices send on green, heard by the monitor UART.
// Vista20P and VistaSE add the timing and formats that differ between panels: check_send_q(), handle_uart_events(),
// monitor_task_sync(), dispatch_fa().

#include "helper_structs.h"
#include "helper_funcs.h"
#include "constants.h"
#include "vista_bus.h"

class VistaECP {
 public:
  VistaECP(VistaBus &vistabus);

  // When the last address mark was sent; track_write_attempts() uses it to spot a missing answer.
  int64_t pulse_mark_time = 0;

  // pulse_marked – true once mark_pulse() has asserted the address pulse on the bus.
  //               Cleared when the panel's F6 ACK is received or after 10 failures.
  bool pulse_marked = false;

  // A packet is loaded and waiting to go out.  Cleared when the panel acknowledges it, or when track_write_attempts()
  // gives up.
  bool req_to_send = false;

  // is_2400      – true when the subclass has detected a 2400-series panel (uses
  //               additional 0xFA / 0xFB message types).
  bool is_2400 = false;

  // SE panels: the panel is in program mode, where F8 carries a 33-byte block.
  bool legacy_programmode = false;

  // --- Frame assembly helpers ---

  // Read up to 'len' bytes through the UART event queue (up to 'timeout' for each) and store them at 'start' in the
  // packet.  'rxbuf_cap' is the size of rxbuf; 'len' is clamped to it.  Returns the number read.
  int get_packet_event(struct ReceivedPacket *received_packet, uint8_t *rxbuf, int start, int len, uart_port_t uart_num,
                       int timeout, QueueHandle_t queue, int rxbuf_cap);

  // The same with blocking reads, for the monitor UART, which has no event queue.
  int get_packet(struct ReceivedPacket *received_packet, uint8_t *rxbuf, int start, int len, uart_port_t uart_num,
                 int timeout, int rxbuf_cap);

  // Encode a packet as an ECP frame (see the .cpp) and write it to the UART.
  int keypad_write(uart_port_t uart_n, const SendPacket &pkt_to_send);

  // Drain the UART event queue into rxbuf, reading at most 'len' bytes.
  // Handles UART_DATA and UART_BREAK events; ignores other event types.
  int uart_read_bytes_event(uart_port_t uart_num, uint8_t *rxbuf, int len, int timeout, QueueHandle_t queue);

  // --- Primary UART dispatch handlers (called from VistaBus::rx_tx_task) ---

  // 0xF2: panel message to a touchscreen (AUI).  A bad checksum gives source 0xCF.
  void dispatch_f2();

  // 0xF6: keypad or AUI poll.  Sends the waiting packet if the address is ours.
  void dispatch_f6(const SendPacket &pkt_to_send);

  // 0xF7: keypad display and status.
  void dispatch_f7();

  // 0xF8: status table (address 25) or phone module traffic; in SE program mode, a 33-byte block.
  void dispatch_f8();

  // 0xF9: poll of the long-range radio, answered inline when we emulate it.
  void dispatch_f9();

  // 0xFB: RF receiver poll, answered inline when we emulate the receiver.
  void dispatch_fb();

  // SE status packet: 4 bytes read at 2400 baud.  Sets legacy_programmode.
  void dispatch_legacy_status_packet(uint8_t header);

  // 0xFE — sent when a hardwired zone is added or deleted in zone programming.
  //        A frame that does not check out goes to the unrecognized bytes.
  void dispatch_fe();

  // Collect a byte from the panel that matched no frame type.  A 0x00 only
  // counts inside a run: the panel ends every frame with one.
  void note_unrecognized_byte(uint8_t b);

  // Queue the collected run as one UNRECOGNIZED packet once the bus has been quiet for K_UNRECOGNIZED_GAP_US, or at
  // once with 'force', when a known header follows.
  void flush_unrecognized(bool force);

  // Enqueue a single-byte debug packet so the application can log unknown headers.
  // 'type' distinguishes primary (0) vs. monitor (1) UART source.
  void dispatch_debug(uint8_t header, uint8_t type);

  // Called on every loop of rx_tx_task: retries an unanswered address mark, and drops the send after 10 misses.
  void track_write_attempts();

  // --- Monitor UART handlers, called from monitor_rx_task ---
  // 'val' is the context word from rx_tx_task: the header, address and type of the poll.  'header' is the first byte
  // read from green.

  // 0xF6: keypad or AUI reply.
  void dispatch_ext_f6(uint32_t val, uint8_t header);

  // 0xF8: reply of the RIS device or phone module (debug log only).
  void dispatch_ext_f8(uint32_t val, uint8_t header);

  // 0xF9: LRR reply.
  void dispatch_ext_f9(uint32_t val, uint8_t header);

  // 0xFA: zone expander reply.  'legacy' selects the SE expander address.
  void dispatch_ext_fa(uint32_t val, uint8_t header, bool legacy);

  // 0xFB: RF receiver reply.
  void dispatch_ext_fb(uint32_t val, uint8_t header);

 protected:
  VistaBus &vistabus_;  // Back-reference to the owning bus for UART / queue access.
  static constexpr const char *TAG = "vista-ecp";

  // Mark 'address' in the panel's addressing window; see the .cpp for the format and timing.
  void mark_pulse_(int uart_num, uint8_t address);

  // Wakes the waiting task on an edge of the RX pin.
  static void IRAM_ATTR gpio_isr_handler(void *args);

  // ESP timer ISR handler — fires when the transmit-window timer expires.
  // Sends 0xFFFFFFFF to unblock a task parked in xTaskNotifyWait().
  static void IRAM_ATTR timer_isr_handler(void *task_handle);

 private:
  // Timing-sensitive inline response to an F9 poll when LRR emulation is active.
  // Must run synchronously (not via the receiveQueue) to meet the panel's ACK window.
  void quick_decode_f9_(const char *cbuf);
  int read_panel_echo_(int timeout_ms);

  // Answer an FB poll as the emulated RF receiver, inside the panel's reply window.
  void quick_decode_fb_(const char *cbuf);

  // Run of unrecognized bytes in progress; touched by rx_tx_task only.
  ReceivedPacket unrecognized_{};
  int64_t unrecognized_last_us_ = 0;

  // Counter for consecutive F6 ACK misses after a pulse mark; reset on success.
  uint8_t ack_failures_ = 0;
};
