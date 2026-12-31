// Copyright (C) 2020 Alain Turbide
// Copyright (C) 2025-2026 Tim Pletcher
//
// This file is part of honeywell-ecp-bus, taken from esphome-vistaECP-idf and derived from esphome-vistaECP
// (https://github.com/Dilbert66/esphome-vistaECP).
//
// Licensed under the GNU Lesser General Public License v2.1.
// See COPYING.LESSER in the project root for details.

// ECP protocol for the older SE panels.  Differences from the 20P:
//   - Keys are sent at 2400 baud 5N1, one per write window, repeated three times.
//   - Keypads send in the low period after a break, so the main task tells the monitor task about breaks
//   (K_SE_NOTIFY_*) as well as polls.
//   - There is one expander, at address 1 with zones 10-17.
//
// Written by Tim Pletcher.
#pragma once

#include "expander_map.h"
#include "protocol_base.h"

// Implements the legacy Vista SE variant of the ECP bus protocol.
class VistaSE : public ProtocolBase<VistaSE> {
 public:
  using ProtocolBase<VistaSE>::ProtocolBase;

  bool legacy_protocol = true;

  // Load the next packet to send into pkt.  The SE bus takes one character per write window, so a
  // multi-character payload is held in burst_ and handed out one character at a time, ahead of anything
  // queued after it.  Only an F1 nudge (type 2, queued at the front) goes in between.
  void check_send_q_impl(SendPacket &pkt) {
    if (this->req_to_send)
      return;
    const bool in_burst = this->burst_pending();
    SendPacket next;
    const bool queued = xQueuePeek(this->vistabus_.sendQueue, &next, 0) == pdPASS;
    if (queued && (!in_burst || next.type == 2)) {
      xQueueReceive(this->vistabus_.sendQueue, &pkt, 0);
      if (pkt.size <= 1) {
        this->req_to_send = true;
        return;
      }
      this->burst_ = pkt;
      this->burst_next_ = 0;
    } else if (!in_burst) {
      return;
    }
    pkt = this->burst_;
    pkt.size = 1;
    pkt.payload[0] = this->burst_.payload[this->burst_next_];
    this->req_to_send = true;  // before the count, so send_pending() never sees a gap
    this->burst_next_++;
  }

  bool burst_pending() const { return this->burst_next_ < this->burst_.size; }

  // Wait for a UART event and return the number of bytes read into buf[0].
  //
  // Zero bytes are idle filler and are dropped.  A break is timed on the RX pin: after more than 20 ms high, the low
  // period is either a write window, where a waiting key is sent, or a mark of about 6 ms ahead of a 2400-baud poll.
  // With no rising edge within 10 ms it is the addressing window.
  int handle_uart_events_impl(const SendPacket &pkt_to_send, uint8_t *buf) {
    int bytes = 0;
    uart_event_t event{};
    // On a timeout 'event' was never written, and garbage could match UART_BREAK.
    if (xQueueReceive(this->vistabus_.uartevtQueue, (void *) &event, pdMS_TO_TICKS(K_PULSE_CYCLE_PERIOD)) != pdPASS)
      return 0;

    switch (event.type) {
      case UART_DATA:
        bytes = uart_read_bytes(this->vistabus_.uart_num, buf, 1, 0);
        if (buf[0] == 0)
          bytes = 0;  // discard idle null bytes
        break;

      case UART_BREAK: {
        static GpioTaskArgs taskargs;
        taskargs.task_handle = this->vistabus_.rx_tx_task_Handle;
        taskargs.pin = this->vistabus_.rx_pin;

        // Notify the monitor task that a break has been detected so it can
        // prepare to switch baud rate and read SE keypad data.
        notify_monitor_(K_SE_NOTIFY_BREAK);
        bool low_started = false;

        if (this->vistabus_.rx_bus_high()) {
          int64_t high_start = esp_timer_get_time();
          // Wait for the falling edge that ends the mark/high period.
          gpio_set_intr_type(this->vistabus_.rx_pin, this->vistabus_.rx_bus_falling_edge());
          gpio_isr_handler_add(this->vistabus_.rx_pin, gpio_isr_handler, (void *) &taskargs);
          // Discard any stale task notification left by a previous mark_pulse or
          // BREAK handling cycle.
          xTaskNotifyStateClear(nullptr);
          if (xTaskNotifyWait(0, 0xFFFFFFFF, nullptr, pdMS_TO_TICKS(535)) == pdPASS) {
            // Notify monitor task that the low period has started.
            notify_monitor_(K_SE_NOTIFY_LOW);
            low_started = true;

            int64_t start = esp_timer_get_time();
            int64_t high_time = start - high_start;

            if (high_time > 20000) {
              gpio_set_intr_type(this->vistabus_.rx_pin, this->vistabus_.rx_bus_rising_edge());
              if (this->req_to_send && pkt_to_send.type == 1 &&
                  (high_time < K_SE_WRITE_WINDOW_BELOW_US || high_time > K_SE_WRITE_WINDOW_ABOVE_US)) {
                // High-time in the valid write window — send one character.
                const esp_timer_create_args_t oneshot_timer_args = {.callback = &timer_isr_handler,
                                                                    .arg = (void *) this->vistabus_.rx_tx_task_Handle,
                                                                    .dispatch_method = ESP_TIMER_ISR,
                                                                    .name = "one-shot"};
                esp_timer_handle_t oneshot_timer;
                esp_timer_create(&oneshot_timer_args, &oneshot_timer);
                esp_timer_start_once(oneshot_timer, 3500);  // 3.5 ms pre-send delay

                xTaskNotifyWait(0, 0xFFFFFFFF, nullptr, pdMS_TO_TICKS(10));
                gpio_set_intr_type(this->vistabus_.rx_pin, GPIO_INTR_ANYEDGE);
                bool data_written = true;
                this->vistabus_.set_baud_fast(false);
                uart_set_stop_bits(this->vistabus_.uart_num, UART_STOP_BITS_1);
                uart_set_word_length(this->vistabus_.uart_num, UART_DATA_5_BITS);
                keypad_write_se_(this->vistabus_.uart_num, pkt_to_send.payload);

                // Retry up to twice if the bus is not acknowledged.
                if (xTaskNotifyWait(0, 0xFFFFFFFF, nullptr, 0) != pdTRUE) {
                  keypad_write_se_(this->vistabus_.uart_num, pkt_to_send.payload);
                  if (xTaskNotifyWait(0, 0xFFFFFFFF, nullptr, 0) != pdTRUE) {
                    keypad_write_se_(this->vistabus_.uart_num, pkt_to_send.payload);
                  } else {
                    data_written = false;
                  }
                } else {
                  data_written = false;
                }

                if (data_written)
                  this->req_to_send = false;

                uart_set_word_length(this->vistabus_.uart_num, UART_DATA_8_BITS);
                uart_set_stop_bits(this->vistabus_.uart_num, UART_STOP_BITS_2);
                this->vistabus_.set_baud_fast(true);

                esp_timer_stop(oneshot_timer);
                esp_timer_delete(oneshot_timer);
              } else if (xTaskNotifyWait(0, 0xFFFFFFFF, nullptr, pdMS_TO_TICKS(10)) == pdPASS) {
                int64_t end = esp_timer_get_time();
                if (end - start > K_BAUD_SWITCH_MARK_MIN_US && end - start < K_BAUD_SWITCH_MARK_MAX_US) {
                  // ~6 ms mark: panel transmitting a 2400 baud packet.
                  if (!this->legacy_programmode) {
                    uart_flush(this->vistabus_.uart_num);
                    uart_read_bytes_event(this->vistabus_.uart_num, buf, 1, pdMS_TO_TICKS(4),
                                          this->vistabus_.uartevtQueue);  // flush leading zero
                    this->vistabus_.set_baud_fast(false);

                    // The first byte comes at 2400 and the rest at 4800, with about one bit time to switch.  So
                    // restore the rate as soon as the event lands: the byte is already in the driver's buffer and can
                    // be read afterward.
                    uart_event_t pre_evt{};
                    bytes = 0;
                    while (xQueueReceive(this->vistabus_.uartevtQueue, (void *) &pre_evt,
                                         pdMS_TO_TICKS(K_PREAMBLE_WAIT_MS)) == pdPASS) {
                      // Skip breaks and errors.
                      if (pre_evt.type != UART_DATA)
                        continue;

                      this->vistabus_.set_baud_fast(true);
                      bytes = uart_read_bytes(this->vistabus_.uart_num, buf, 1, 0);
                      break;
                    }

                    // No byte arrived within the window: restore the
                    // divider anyway so the port is not left at 2400.
                    if (bytes <= 0)
                      this->vistabus_.set_baud_fast(true);

                    this->is_2400 = true;
                  } else {
                    uart_read_bytes_event(this->vistabus_.uart_num, buf, 1, pdMS_TO_TICKS(4),
                                          this->vistabus_.uartevtQueue);  // flush leading zero
                    bytes = uart_read_bytes_event(this->vistabus_.uart_num, buf, 1, pdMS_TO_TICKS(15),
                                                  this->vistabus_.uartevtQueue);
                  }
                }
              } else if (this->req_to_send && !this->pulse_marked && pkt_to_send.type == 2) {
                // Expansion device pulse-mark window.
                mark_pulse_(this->vistabus_.uart_num, pkt_to_send.keypadaddress);
                this->pulse_marked = true;
                this->pulse_mark_time = esp_timer_get_time();
              }
            }
          }
          gpio_isr_handler_remove(this->vistabus_.rx_pin);
        }

        // The break was over before it was handled, or it never ended: no key
        // window follows, so put the monitor back to reading replies.
        if (!low_started)
          notify_monitor_(K_SE_NOTIFY_CANCEL);
        break;
      }
      default:
        break;
    }
    return bytes;
  }

  // Wait for rx_tx_task to announce something to read on green:
  //   K_SE_NOTIFY_BREAK   get ready for a key: 2400 baud 5N1, then wait for LOW
  //   K_SE_NOTIFY_LOW     read the key and queue it
  //   K_SE_NOTIFY_CANCEL  no key window follows
  //   anything else       a poll: return the first byte of the reply
  int monitor_task_sync_impl(uint8_t *buf, uint32_t &val) {
    ReceivedPacket rcvd_ext_pkt{};
    rcvd_ext_pkt.type = 1;
    int bytes = 0;

    // No poll for half a second, so anything still buffered is an orphan and would offset every later read.  See
    // K_MONITOR_SYNC_NOTIFY_WAIT_MS and the 20P version.
    if (xTaskNotifyWait(0xFFFFFFFF, 0xFFFFFFFF, &val, pdMS_TO_TICKS(K_MONITOR_SYNC_NOTIFY_WAIT_MS)) != pdPASS) {
      uart_flush(this->vistabus_.ext_uart_num);
      return 0;
    }

    if (val == K_SE_NOTIFY_CANCEL)
      return 0;

    if (val == K_SE_NOTIFY_BREAK || val == K_SE_NOTIFY_LOW) {
      // Drop leftovers, which would be read as the start of the key.  Not once the low period has begun: the key may
      // already be arriving.
      if (val == K_SE_NOTIFY_BREAK)
        drain_poll_requests_();

      this->vistabus_.set_baud_fast(this->vistabus_.ext_uart_num, false);
      uart_set_stop_bits(this->vistabus_.ext_uart_num, UART_STOP_BITS_1);
      uart_set_word_length(this->vistabus_.ext_uart_num, UART_DATA_5_BITS);
      buf[0] = 0;

      // The main task always follows a break with LOW or CANCEL; the time limit is a backstop.  A poll that ends the
      // wait is kept, so its reply is still read below.
      while (val == K_SE_NOTIFY_BREAK) {
        if (xTaskNotifyWait(0, 0xFFFFFFFF, &val, pdMS_TO_TICKS(K_SE_LOW_WAIT_MS)) != pdPASS)
          val = K_SE_NOTIFY_CANCEL;
      }

      if (val == K_SE_NOTIFY_LOW) {
        rcvd_ext_pkt.source = 0xDD;  // VistaSE protocol keypad data
        // The caller's buffer holds only one byte.
        uint8_t se_buf[3] = {};
        bytes = this->get_packet(&rcvd_ext_pkt, se_buf, 0, 1, this->vistabus_.ext_uart_num,
                                 pdMS_TO_TICKS(K_SE_KEY_FIRST_WAIT_MS), sizeof(se_buf));
        if (bytes == 1)
          bytes += this->get_packet(&rcvd_ext_pkt, se_buf + 1, 1, 2, this->vistabus_.ext_uart_num,
                                    pdMS_TO_TICKS(K_SE_KEY_NEXT_WAIT_MS), sizeof(se_buf) - 1);
      }
      uart_set_word_length(this->vistabus_.ext_uart_num, UART_DATA_8_BITS);
      uart_set_stop_bits(this->vistabus_.ext_uart_num, UART_STOP_BITS_2);
      this->vistabus_.set_baud_fast(this->vistabus_.ext_uart_num, true);

      if (bytes) {
        uart_flush(this->vistabus_.ext_uart_num);
        xQueueSend(this->vistabus_.receiveQueue, &rcvd_ext_pkt, pdMS_TO_TICKS(0));
      }
      if (val == K_SE_NOTIFY_LOW || val == K_SE_NOTIFY_CANCEL)
        return 0;
    }

    bytes = uart_read_bytes(this->vistabus_.ext_uart_num, buf, 1, pdMS_TO_TICKS(K_MONITOR_SYNC_READ_WAIT_MS));
    return bytes;
  }

  // Answer an FA poll as the emulated expander, inside the panel's reply window.
  //   F1: zone report for the message at the head of deviceMsgQueue
  //   F7: status reply with the zone fault bits
  void quick_decode_fa_impl(const char *cbuf) {
    VistaBus::EmulatedExpander *expander = vistabus_.get_expander(0x01);
    char lcbuf[5];
    char type = cbuf[3];
    char exp_sequence = (cbuf[2] == 0x20 ? 0x35 : 0x30);

    if (type == 0xF1) {
      // Zones run 10-17, so zone 10 is at z=1 and zone 17 wraps to z=0, which lcbuf[2] = 1 marks.
      //
      // The panel sends F1 only in answer to a nudge of ours, so a message is waiting; the timeout is insurance.
      // Reply only if one was dequeued: the defaults make a valid frame for zone 0.
      DeviceMsg exp_msg{};
      if (xQueueReceive(vistabus_.deviceMsgQueue, &exp_msg, pdMS_TO_TICKS(25)) == pdPASS) {
        lcbuf[0] = 0x01;
        lcbuf[1] = exp_sequence;
        uint8_t z = (exp_msg.source - 1) & 0x07;
        lcbuf[2] = z ? 0 : 0x01;
        lcbuf[3] = (z << 5) ^ (0x10 * exp_msg.msg);
        lcbuf[4] = calc_chksum_two(lcbuf, 0, 4);
        uart_write_bytes(vistabus_.uart_num, lcbuf, 5);
      }
    } else if (type == 0xF7 && expander != nullptr) {
      // Fault / supervision poll: reply with stored bitmasks.
      lcbuf[0] = 0xF0;
      lcbuf[1] = exp_sequence;
      lcbuf[2] = expander->zone_status_bits;
      lcbuf[3] = expander->supervision_bits;
      lcbuf[4] = calc_chksum_two(lcbuf, 0, 4);
      uart_write_bytes(vistabus_.uart_num, lcbuf, 5);
    }
  }

  // Read the rest of an FA poll, tell the monitor task about it and answer it if the expander is emulated.
  void dispatch_fa_impl() {
    uint8_t data[K_FA_LEGACY_MESSAGE_LENGTH + 1];
    ReceivedPacket received_packet{};
    received_packet.type = 0;
    received_packet.payload[0] = 0xFA;
    uint8_t length = K_FA_LEGACY_MESSAGE_LENGTH;

    int rx_bytes = this->get_packet_event(&received_packet, data, 1, length - 1, vistabus_.uart_num,
                                          pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue, sizeof(data));
    // Bit 4 of the sequence byte adds a data byte on a V20P; assumed here, since no SE panel has been seen sending it.
    if (rx_bytes == length - 1 &&
        (static_cast<uint8_t>(received_packet.payload[2]) & esphome::alarm_panel::K_FA_SEQ_HAS_DATA) != 0) {
      rx_bytes += this->get_packet_event(&received_packet, data, length, 1, vistabus_.uart_num,
                                         pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue, sizeof(data));
    }
    bool chk = valid_chksum(received_packet.payload, 0, rx_bytes + 1);
    if (chk) {
      uint32_t val = 0xFA << 16 | (received_packet.payload[1] << 8) | received_packet.payload[3];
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
  SendPacket burst_{};  // multi-character payload being sent
  int burst_next_{0};   // index in burst_ of the next character to send

  // Empty the monitor port, passing on only the poll requests: a device asks to
  // be polled by sending a byte with just its own address bit clear.
  void drain_poll_requests_() {
    uint8_t value = 0;
    for (int i = 0; i < 8 && uart_read_bytes(this->vistabus_.ext_uart_num, &value, 1, 0) == 1; i++) {
      if (__builtin_popcount(value) != 7)
        continue;
      ReceivedPacket request{};
      request.type = 1;
      request.source = 0xDD;
      request.payload[0] = static_cast<char>(value);
      request.size = 1;
      xQueueSend(this->vistabus_.receiveQueue, &request, 0);
    }
    uart_flush(this->vistabus_.ext_uart_num);
  }

  void notify_monitor_(uint32_t val) {
    if (this->vistabus_.monitor_rx_task_Handle != nullptr)
      xTaskNotify(this->vistabus_.monitor_rx_task_Handle, val, eSetValueWithOverwrite);
  }

  // Send one key in the SE code:
  //   0-9 -> 00-09   * -> 0A   # -> 0B   F -> 0C   M -> 0D   P -> 0E   G -> 0F   A-D -> 1C-1F
  int keypad_write_se_(uart_port_t uart_n, const char *character) {
    char outbuffer[2];
    memset(outbuffer, '\0', sizeof(outbuffer));
    if (character[0] >= 0x30 && character[0] <= 0x39) {
      outbuffer[0] = (character[0] - 0x30);
    } else if (character[0] == 0x23) {
      outbuffer[0] = 0x0B;
    } else if (character[0] == 0x2A) {
      outbuffer[0] = 0x0A;
    } else if (character[0] == 0x46) {
      outbuffer[0] = 0x0C;
    } else if (character[0] == 0x4D) {
      outbuffer[0] = 0x0D;
    } else if (character[0] == 0x50) {
      outbuffer[0] = 0x0E;
    } else if (character[0] == 0x47) {
      outbuffer[0] = 0x0F;
    } else if (character[0] >= 0x41 && character[0] <= 0x44) {
      outbuffer[0] = (character[0] - 0x25);
    }
    uart_tx_chars(uart_n, outbuffer, 1);
    return uart_wait_tx_done(uart_n, pdMS_TO_TICKS(10));
  }
};
