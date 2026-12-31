// Copyright (C) 2020 Alain Turbide
// Copyright (C) 2025-2026 Tim Pletcher
//
// This file is part of honeywell-ecp-bus, taken from esphome-vistaECP-idf and derived from esphome-vistaECP
// (https://github.com/Dilbert66/esphome-vistaECP).
//
// Licensed under the GNU Lesser General Public License v2.1.
// See COPYING.LESSER in the project root for details.

// ECP protocol for the Vista 15P / 20P panels: 4800 baud 8E2, except that the first byte of an FA or FB poll is sent
// at 2400 after a mark of about 6 ms.
//
// Written by Tim Pletcher.
#pragma once

#include "expander_map.h"
#include "protocol_base.h"

// Implements the Vista 15P / 20P variant of the ECP bus protocol.
class Vista20P : public ProtocolBase<Vista20P> {
 public:
  using ProtocolBase<Vista20P>::ProtocolBase;

  bool legacy_protocol = false;

  // Payloads go out whole on this bus; see VistaSE.
  bool burst_pending() const { return false; }

  // Load the next packet to send into pkt, merging queued keys for the same address into one frame of up to 24 bytes.
  void check_send_q_impl(SendPacket &pkt) {
    while (uxQueueMessagesWaiting(this->vistabus_.sendQueue)) {
      if (!req_to_send) {
        xQueueReceive(this->vistabus_.sendQueue, &pkt, 0);
        req_to_send = true;
        // Iterate the sequence byte if this packet matches the last
        // send — prevents the panel ignoring a rapid re-send.
        if (pkt.sequence == last_sequence_ && pkt.keypadaddress == last_address_)
          pkt.sequence += 0x40;
        this->last_sequence_ = pkt.sequence;
        this->last_address_ = pkt.keypadaddress;
      } else {
        // Merge the next packet if it also holds keys for this address and fits.
        //
        // Only keys (type 1) merge.  An address mark (type 2) has no payload, so merging would swallow it.  AUI
        // queries (type 0) share the address with keys_from_aui: a key would spoil the query, and a query would be
        // translated as if typed.
        SendPacket next_pkt;
        xQueuePeek(this->vistabus_.sendQueue, &next_pkt, pdMS_TO_TICKS(0));
        if (pkt.type == 1 && next_pkt.type == 1 && next_pkt.keypadaddress == pkt.keypadaddress &&
            (next_pkt.size + pkt.size) <= 24) {
          xQueueReceive(this->vistabus_.sendQueue, &next_pkt, 0);
          memcpy(pkt.payload + pkt.size, next_pkt.payload, next_pkt.size);
          pkt.size += next_pkt.size;
        } else {
          break;
        }
      }
    }
  }

  // Wait for a UART event and return the number of bytes read into buf[0].
  //
  // A break starts one of two things, told apart by timing the low period on the RX pin:
  //   about 6 ms: an FA or FB poll follows, its first byte at 2400 baud
  //   no rising edge within 10 ms: the addressing window, where a waiting send marks its address
  int handle_uart_events_impl(const SendPacket &pkt_to_send, uint8_t *buf) {
    int bytes = 0;
    uart_event_t event{};
    // On a timeout 'event' was never written, and garbage could match UART_BREAK.
    if (xQueueReceive(this->vistabus_.uartevtQueue, (void *) &event, pdMS_TO_TICKS(K_PULSE_CYCLE_PERIOD)) != pdPASS)
      return 0;

    switch (event.type) {
      case UART_DATA:
        bytes = uart_read_bytes(this->vistabus_.uart_num, buf, 1, 0);
        break;

      case UART_BREAK: {
        static GpioTaskArgs taskargs;
        taskargs.task_handle = this->vistabus_.rx_tx_task_Handle;
        taskargs.pin = this->vistabus_.rx_pin;
        if (this->vistabus_.rx_bus_high()) {
          // Wait for the falling edge that ends the break/mark period.
          gpio_set_intr_type(this->vistabus_.rx_pin, this->vistabus_.rx_bus_falling_edge());
          gpio_isr_handler_add(this->vistabus_.rx_pin, gpio_isr_handler, (void *) &taskargs);
          // Discard any stale task notification left by a previous
          // mark_pulse_ or BREAK handling cycle.
          xTaskNotifyStateClear(nullptr);
          if (xTaskNotifyWait(0, 0xFFFFFFFF, nullptr, pdMS_TO_TICKS(535)) == pdPASS) {
            int64_t start = esp_timer_get_time();
            // Now wait for the rising edge that ends the low period.
            gpio_set_intr_type(this->vistabus_.rx_pin, this->vistabus_.rx_bus_rising_edge());
            if (xTaskNotifyWait(0, 0xFFFFFFFF, nullptr, pdMS_TO_TICKS(10)) == pdPASS) {
              int64_t end = esp_timer_get_time();
              if (end - start > K_BAUD_SWITCH_MARK_MIN_US && end - start < K_BAUD_SWITCH_MARK_MAX_US) {
                // 6 ms mark: panel is transmitting a 2400 baud packet.
                uart_flush(this->vistabus_.uart_num);
                uart_read_bytes_event(this->vistabus_.uart_num, buf, 1, pdMS_TO_TICKS(4),
                                      this->vistabus_.uartevtQueue);  // flush leading zero
                this->vistabus_.set_baud_fast(false);

                // The first byte comes at 2400 and the rest at 4800, with about one bit time (208 us) to switch.  So
                // restore the rate as soon as the event lands: the byte is already in the driver's buffer and can be
                // read afterward.
                uart_event_t pre_evt{};
                bytes = 0;

                while (xQueueReceive(this->vistabus_.uartevtQueue, (void *) &pre_evt,
                                     pdMS_TO_TICKS(K_PREAMBLE_WAIT_MS)) == pdPASS) {
                  // BREAK and error events are not the preamble
                  // byte; keep waiting for the one that is.
                  if (pre_evt.type != UART_DATA)
                    continue;

                  this->vistabus_.set_baud_fast(true);
                  bytes = uart_read_bytes(this->vistabus_.uart_num, buf, 1, 0);
                  break;
                }

                if (bytes <= 0)
                  this->vistabus_.set_baud_fast(true);

                this->is_2400 = true;
              }
            } else if (this->req_to_send && !this->pulse_marked) {
              // No rising edge within 10 ms — panel opened a write window.
              mark_pulse_(this->vistabus_.uart_num, pkt_to_send.keypadaddress);
              this->pulse_marked = true;
              this->pulse_mark_time = esp_timer_get_time();
            }
          }
          gpio_isr_handler_remove(this->vistabus_.rx_pin);
        }
        break;
      }
      default:
        break;
    }
    return bytes;
  }

  // Wait for rx_tx_task to say what the panel polled, then read the first byte of the reply from green.
  //
  // The notification comes first because a byte means nothing without its poll.  The UART buffers the reply
  // meanwhile, so nothing is lost.
  int monitor_task_sync_impl(uint8_t *buf, uint32_t &val) {
    // Bounded, so that the task sees a stop request; see K_MONITOR_SYNC_NOTIFY_WAIT_MS.
    if (xTaskNotifyWait(0xFFFFFFFF, 0xFFFFFFFF, &val, pdMS_TO_TICKS(K_MONITOR_SYNC_NOTIFY_WAIT_MS)) != pdPASS) {
      // No poll for half a second, so anything still buffered is an orphan: the reply to a poll that arrived
      // corrupted.  Each notification reads one reply, so an orphan would offset every read after it.
      uart_flush(this->vistabus_.ext_uart_num);
      return 0;
    }

    return uart_read_bytes(this->vistabus_.ext_uart_num, buf, 1, pdMS_TO_TICKS(K_MONITOR_SYNC_READ_WAIT_MS));
  }

  // Answer an FA poll as an emulated expander, inside the panel's reply window.
  //   F1: zone report for the message at the head of deviceMsgQueue
  //   F7: status reply with the open/closed and supervision bits
  void quick_decode_fa_impl(const char *cbuf) {
    char type = cbuf[4];
    char seq = cbuf[3];
    char lcbuf[5];
    uint8_t exp_sequence = (seq == 0x20 || seq == 0x21 ? 0x34 : 0x31);

    const uint8_t address = esphome::alarm_panel::expander_address_from_poll_bit(static_cast<uint8_t>(cbuf[2]));
    const bool valid_address = address != 0;

    if (!vistabus_.emulated_expanders.empty() && valid_address)  // check if any emulated expanders are present
    {
      VistaBus::EmulatedExpander *expander = vistabus_.get_expander(address);
      if (expander != nullptr) {
        if (type == 0xF1) {
          // The panel sends F1 only in answer to a nudge of ours, so a message is waiting; the timeout is insurance.
          // Reply only if one was dequeued: the defaults make a valid frame for zone 0.
          DeviceMsg exp_msg{};
          if (xQueueReceive(vistabus_.deviceMsgQueue, &exp_msg, pdMS_TO_TICKS(25)) == pdPASS) {
            lcbuf[0] = address;
            lcbuf[1] = exp_sequence;
            uint8_t z = exp_msg.source & 0x07;
            lcbuf[2] = z ? 0 : 0x01;
            lcbuf[3] = (z << 5) ^ (0x10 * exp_msg.msg);
            lcbuf[4] = calc_chksum_two(lcbuf, 0, 4);
            uart_write_bytes(vistabus_.uart_num, lcbuf, 5);
          }
        } else if (type == 0xF7) {
          // Fault / supervision poll: reply with stored bitmasks.
          lcbuf[0] = 0xF0;
          lcbuf[1] = exp_sequence;
          lcbuf[2] = expander->zone_status_bits;
          lcbuf[3] = expander->supervision_bits;
          lcbuf[4] = calc_chksum_two(lcbuf, 0, 4);
          uart_write_bytes(vistabus_.uart_num, lcbuf, 5);
        }
      }
    }
  }

  // Read the rest of an FA poll, tell the monitor task about it and answer it if the expander is emulated.
  void dispatch_fa_impl() {
    uint8_t data[K_FA_MESSAGE_LENGTH + 2];
    ReceivedPacket received_packet{};
    received_packet.type = 0;
    received_packet.payload[0] = 0xFA;
    uint8_t length = K_FA_MESSAGE_LENGTH;

    int rx_bytes = this->get_packet_event(&received_packet, data, 1, length - 1, vistabus_.uart_num,
                                          pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue, sizeof(data));
    if (rx_bytes == length - 1) {
      const int extra = esphome::alarm_panel::fa_extra_bytes(received_packet.payload);
      if (extra > 0) {
        rx_bytes += this->get_packet_event(&received_packet, data, length, extra, vistabus_.uart_num,
                                           pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue, sizeof(data));
      }
    }
    bool chk = valid_chksum(received_packet.payload, 0, rx_bytes + 1);
    if (chk) {
      const auto poll = esphome::alarm_panel::decode_fa_poll(received_packet.payload);
      const uint32_t val = 0xFAu << 16 | static_cast<uint32_t>(poll.address) << 8 | poll.type;
      if (vistabus_.monitor_rx_task_Handle != nullptr)
        xTaskNotify(vistabus_.monitor_rx_task_Handle, val, eSetValueWithOverwrite);
      if (vistabus_.EXPemulation)
        this->quick_decode_fa(received_packet.payload);
      received_packet.source = 0xFA;
    } else {
      received_packet.source = 0xCF;
    }

    xQueueSend(vistabus_.receiveQueue, &received_packet, pdMS_TO_TICKS(0));
  }

 private:
  uint8_t last_sequence_ = 0;
  uint8_t last_address_ = 99;
};
