// Copyright (C) 2020 Alain Turbide
// Copyright (C) 2025-2026 Tim Pletcher
//
// This file is part of honeywell-ecp-bus, taken from esphome-vistaECP-idf and derived from esphome-vistaECP
// (https://github.com/Dilbert66/esphome-vistaECP).
//
// Licensed under the GNU Lesser General Public License v2.1.
// See COPYING.LESSER in the project root for details.

#include "ecp_bus/ecp_protocol.h"

#include <algorithm>
#include "hal/uart_ll.h"
#include "ecp_bus/vista_bus.h"
#include "ecp_bus/expander_map.h"

VistaECP::VistaECP(VistaBus &vistabus) : vistabus_(vistabus) {}

// --- ISR handlers ---

// GPIO edge ISR: wakes the waiting task.  The notified value only has to differ from the timer sentinel below.
// IRAM_ATTR belongs on the declaration only: it embeds __COUNTER__ in the section name, so repeating it here would
// name a second section for the same function.
void VistaECP::gpio_isr_handler(void *args) {
  GpioTaskArgs *taskargs = (GpioTaskArgs *) args;
  BaseType_t x_higher_priority_task_woken;
  x_higher_priority_task_woken = pdFALSE;
  // eSetValueWithOverwrite: the task only needs the most recent edge, not a history.
  xTaskNotifyFromISR(taskargs->task_handle, 1, eSetValueWithOverwrite, &x_higher_priority_task_woken);
  portYIELD_FROM_ISR(x_higher_priority_task_woken);
}

// Timer ISR: sends 0xFFFFFFFF to end a wait when the transmit window is over.
void VistaECP::timer_isr_handler(void *task_handle) {
  TaskHandle_t th = (TaskHandle_t) task_handle;
  BaseType_t x_higher_priority_task_woken;
  x_higher_priority_task_woken = pdFALSE;
  xTaskNotifyFromISR(th, 0xFFFFFFFF, eSetValueWithOverwrite, &x_higher_priority_task_woken);
  portYIELD_FROM_ISR(x_higher_priority_task_woken);
}

// --- UART helpers ---

// Read up to 'len' bytes, driven by the UART event queue.  One event can cover several bytes if the ISR ran late, so
// all of event.size is read.  Breaks mark the gaps between frames and are skipped.
// Returns the number of bytes read, which is less than 'len' on a timeout.
int VistaECP::uart_read_bytes_event(uart_port_t uart_num, uint8_t *rxbuf, int len, int timeout, QueueHandle_t queue) {
  uart_event_t event;
  int bytes = 0;
  while (bytes < len) {
    if (!(xQueueReceive(queue, (void *) &event, timeout) == pdPASS))
      break;
    switch (event.type) {
      case UART_DATA: {
        const int want = std::min(std::max(static_cast<int>(event.size), 1), len - bytes);
        const int got = uart_read_bytes(uart_num, &rxbuf[bytes], want, 0);
        // An event whose bytes are already gone (after a uart_flush) still counts as one: the 2400-baud "flush
        // leading zero" reads depend on consuming exactly one event.
        bytes += got > 0 ? got : 1;
        break;
      }
      case UART_BREAK:
        // Break condition — normal inter-frame gap on the ECP bus; ignore.
        break;
      default:
        break;
    }
  }
  return bytes;
}

// Wait for the rising edge that clocks an address byte onto the bus, then write 'byte' straight to the TX FIFO.
// Returns false, with nothing written, if the transmit-window timer fired, or if no edge came and 'send_without_edge'
// is false.
//
// Address bytes 2 and 3 are sent even without an edge: a 4140XMPT2 gives only one edge per window (all 259 captured),
// and its keypads at addresses 20-22 rely on those bytes going out on the timeout.
//
// The byte must start within a fraction of a bit (208 us) of the edge.  One bit late, it marks the wrong addresses
// and the panel polls devices that never asked.  uart_write_bytes() runs from flash and took up to 215 us after an
// idle spell, so the wait and the FIFO write share this IRAM function.  noinline keeps it from being folded into its
// flash-resident caller.
//
// Needs room in the TX FIFO, which the uart_wait_tx_done() at the top of mark_pulse_() ensures.
static bool IRAM_ATTR __attribute__((noinline)) send_pulse_byte_on_edge(uart_dev_t *hw, uint8_t byte,
                                                                        uint32_t timeout_ms, bool send_without_edge) {
  // Matches the value sent by VistaECP::timer_isr_handler().  Only the SE
  // protocol arms that timer, but mark_pulse() is shared by both.
  constexpr uint32_t k_tx_window_timer_sentinel = 0xFFFFFFFF;

  uint32_t notified = 0;
  if (xTaskNotifyWait(0, 0xFFFFFFFF, &notified, pdMS_TO_TICKS(timeout_ms)) != pdPASS) {
    if (!send_without_edge)
      return false;
  } else if (notified == k_tx_window_timer_sentinel) {
    return false;
  }
  uart_ll_write_txfifo(hw, &byte, 1);
  return true;
}

// Mark 'address' in the panel's addressing window, asking to be polled.
//
// The address is a one-hot, active-low bit spread over up to three bytes:
//   byte 0: addresses 0-7
//   byte 1: addresses 8-15 (0xFF when the address is higher)
//   byte 2: addresses 16-23
//
// The panel holds the bus low for about 13 ms, then gives a rising edge for each byte.  Parity is off for these bytes
// because the pattern is a mark, not ECP data.
void VistaECP::mark_pulse_(int uart_num, uint8_t address) {
  const uart_port_t port = static_cast<uart_port_t>(uart_num);

  // Let any earlier write finish: a parity change corrupts bytes still in the TX FIFO.
  uart_wait_tx_done(port, pdMS_TO_TICKS(30));

  uart_set_parity(port, UART_PARITY_DISABLE);

  char snd_data[3];
  if (address < 8) {
    // Address fits in the first byte; subsequent bytes are 0 (no mark needed).
    snd_data[0] = ~(0x01 << (address & 0x07));  // active-low bit for this address
    snd_data[1] = 0;
    snd_data[2] = 0;
  } else if (address < 16) {
    // Address falls in the second byte range; first byte is 0xFF (all clear).
    snd_data[0] = 0xFF;
    snd_data[1] = ~(0x01 << (address & 0x07));
    snd_data[2] = 0;
  } else {
    // Address falls in the third byte range.
    snd_data[0] = 0xFF;
    snd_data[1] = 0xFF;
    snd_data[2] = ~(0x01 << (address & 0x07));
  }

  // Timeouts as originally tuned: a wider window for the panel to release the
  // bus after the 13 ms low, then one edge period for each follow-on byte.
  constexpr uint32_t k_first_edge_wait_ms = 8;
  constexpr uint32_t k_next_edge_wait_ms = 4;

  // Pulse bytes go straight into the FIFO (see send_pulse_byte_on_edge()).
  uart_dev_t *const hw = UART_LL_GET_HW(uart_num);

  // Written as a lambda so every exit below shares the one parity-restore path
  // at the bottom; an early return here must never leave parity disabled.
  auto send_pulse_bytes = [&]() {
    // First edge: the panel releases the bus after the 13 ms low.  Without it there was no window.
    if (!send_pulse_byte_on_edge(hw, static_cast<uint8_t>(snd_data[0]), k_first_edge_wait_ms, false)) {
      ECP_LOGD(TAG,
               "mark_pulse: no rising edge within %ums for address %u; "
               "pulse abandoned",
               static_cast<unsigned>(k_first_edge_wait_ms), static_cast<unsigned>(address));
      return;
    }

    // The common case (address below 8).  Return now: this task is not serving UART events while it waits, and
    // received bytes are misread while parity is off.
    if (snd_data[1] == 0 && snd_data[2] == 0)
      return;

    // Second byte.  Never zero here: addresses 16-23 carry 0xFF in it.  Newer panels give the edges about 3 ms apart;
    // older ones give no second edge, so the byte goes out when the wait ends.
    if (!send_pulse_byte_on_edge(hw, static_cast<uint8_t>(snd_data[1]), k_next_edge_wait_ms, true))
      return;

    if (snd_data[2] == 0)
      return;

    // Wait for the third rising edge, or the end of the wait, and send the third byte.
    send_pulse_byte_on_edge(hw, static_cast<uint8_t>(snd_data[2]), k_next_edge_wait_ms, true);
  };

  send_pulse_bytes();

  // As at the top: the last byte must be out before parity changes back.
  uart_wait_tx_done(port, pdMS_TO_TICKS(30));

  uart_set_parity(port, UART_PARITY_EVEN);

  // Drop our own pulse from the monitor UART, which hears everything sent on green.  No notification goes with it, so
  // it would be read as the start of the next reply.  Nothing else is on the wire in the addressing window.
  if (vistabus_.monitor_rx_task_Handle != nullptr)
    uart_flush(vistabus_.ext_uart_num);
}

// Store rx_bytes at offset 'start' of the payload, clamped to its capacity.  A frame that exactly fills it has no
// terminator; frames are read by 'size', not as strings.
// Returns the number of bytes stored.
static int store_packet_payload(struct ReceivedPacket *received_packet, const uint8_t *rxbuf, int start, int rx_bytes) {
  const int cap = static_cast<int>(sizeof(received_packet->payload));
  if (start < 0)
    start = 0;
  if (start > cap)
    start = cap;
  if (rx_bytes < 0)
    rx_bytes = 0;
  if (start + rx_bytes > cap)
    rx_bytes = cap - start;  // never copy past the buffer

  memcpy(received_packet->payload + start, rxbuf, static_cast<size_t>(rx_bytes));

  const int total = start + rx_bytes;
  if (total < cap)
    received_packet->payload[total] = '\0';  // terminate only if room
  received_packet->size = total;
  return rx_bytes;
}

// Limit a read to the caller's buffer.  Several lengths come straight from the panel, and the UART read fills the
// buffer before store_packet_payload() can clamp anything.
static int clamp_read_len(int len, int rxbuf_cap, const char *who) {
  if (len < 0)
    len = 0;
  if (len > rxbuf_cap) {
    ECP_LOGW("vista-ecp", "%s: requested length %d exceeds buffer capacity %d; clamping.", who, len, rxbuf_cap);
    len = rxbuf_cap;
  }
  return len;
}

int VistaECP::get_packet_event(struct ReceivedPacket *received_packet, uint8_t *rxbuf, int start, int len,
                               uart_port_t uart_num, int timeout, QueueHandle_t queue, int rxbuf_cap) {
  len = clamp_read_len(len, rxbuf_cap, "get_packet_event");
  int rx_bytes = uart_read_bytes_event(uart_num, rxbuf, len, timeout, queue);
  rx_bytes = store_packet_payload(received_packet, rxbuf, start, rx_bytes);
  return rx_bytes;
}

int VistaECP::get_packet(struct ReceivedPacket *received_packet, uint8_t *rxbuf, int start, int len,
                         uart_port_t uart_num, int timeout, int rxbuf_cap) {
  len = clamp_read_len(len, rxbuf_cap, "get_packet");
  int rx_bytes = uart_read_bytes(uart_num, rxbuf, len, timeout);
  rx_bytes = store_packet_payload(received_packet, rxbuf, start, rx_bytes);
  return rx_bytes;
}

// --- keypad_write — ECP frame encoder ---

// Build the wire frame for pkt_to_send and write it:
//   [0]    sequence number, which the panel echoes as the acknowledgment
//   [1]    payload length + 1 (for the checksum)
//   [2..]  payload
//   [last] two's-complement checksum
//
// Type 1 payloads are ASCII keys and are translated:
//   0-9 -> 00-09   * -> 0A   # -> 0B   F -> 0C   M -> 0D   P -> 0E   G -> 0F   A-D -> 1C-1F
//
// Type 0 payloads are already encoded and go out as they are.
int VistaECP::keypad_write(const uart_port_t uart_n, const SendPacket &pkt_to_send) {
  // A frame is the payload plus 3 bytes: sequence, length and checksum.
  const int max_payload = static_cast<int>(sizeof(pkt_to_send.payload));
  int size = pkt_to_send.size;
  if (size < 0)
    size = 0;
  if (size > max_payload)
    size = max_payload;

  char outbuffer[sizeof(pkt_to_send.payload) + 3];
  memset(outbuffer, '\0', sizeof(outbuffer));
  outbuffer[0] = pkt_to_send.sequence;
  outbuffer[1] = size + 1;  // length field includes itself

  uint8_t chksum = 0;
  chksum += outbuffer[0] + outbuffer[1];

  for (int i = 2; i < size + 2; i++) {
    if (pkt_to_send.type == 0)  // write direct as hex — no translation needed
    {
      outbuffer[i] = pkt_to_send.payload[i - 2];
    } else  // translate from ASCII keypad characters to ECP codes
    {
      if (pkt_to_send.payload[i - 2] >= 0x30 && pkt_to_send.payload[i - 2] <= 0x39) {
        outbuffer[i] = (pkt_to_send.payload[i - 2] - 0x30);  // '0'–'9' → 0–9
      } else if (pkt_to_send.payload[i - 2] == 0x23) {
        outbuffer[i] = 0x0B;  // '#'
      } else if (pkt_to_send.payload[i - 2] == 0x2A) {
        outbuffer[i] = 0x0A;  // '*'
      } else if (pkt_to_send.payload[i - 2] == 0x46) {
        outbuffer[i] = 0x0C;  // 'F' — function key
      } else if (pkt_to_send.payload[i - 2] == 0x4D) {
        outbuffer[i] = 0x0D;  // 'M'
      } else if (pkt_to_send.payload[i - 2] == 0x50) {
        outbuffer[i] = 0x0E;  // 'P'
      } else if (pkt_to_send.payload[i - 2] == 0x47) {
        outbuffer[i] = 0x0F;  // 'G'
      } else if (pkt_to_send.payload[i - 2] >= 0x41 && pkt_to_send.payload[i - 2] <= 0x44) {
        outbuffer[i] = (pkt_to_send.payload[i - 2] - 0x25);  // 'A'–'D' → 0x1C–0x1F
      }
    }
    chksum += outbuffer[i];
  }

  // Two's-complement checksum: ~sum + 1, so that all bytes (including the
  // checksum itself) sum to 0x00 modulo 256.
  outbuffer[size + 2] = ~chksum + 1;

  return uart_write_bytes(uart_n, outbuffer, size + 3);
}

// --- Primary UART dispatch handlers ---

// 0xF2: panel message to a touchscreen (AUI).  A length byte, then the body and checksum.
void VistaECP::dispatch_f2() {
  uint8_t data[K_RX_BUF_SIZE + 1];
  ReceivedPacket received_packet{};
  received_packet.type = 0;
  received_packet.payload[0] = 0xF2;

  // Read the length byte (second byte of the frame).
  int rx_bytes =
      this->uart_read_bytes_event(vistabus_.uart_num, data, 1, pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue);
  if (rx_bytes != 1)
    return;  // Length byte never arrived, so data[0] is still uninitialized.
             // No length, no packet: guessing one would swallow part of the next frame.
  received_packet.payload[1] = data[0];

  // Unsigned, so a length above 0x7F is not taken as negative.
  rx_bytes = this->get_packet_event(
      &received_packet, data, 2, static_cast<int>(static_cast<uint8_t>(received_packet.payload[1])), vistabus_.uart_num,
      pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue, sizeof(data));

  const bool f2_ok = valid_chksum(received_packet.payload, 0, rx_bytes + 2);
  received_packet.source = f2_ok ? 0xF2 : 0xCF;  // 0xCF = checksum failure marker

  xQueueSend(vistabus_.receiveQueue, &received_packet, pdMS_TO_TICKS(0));
}

// 0xF6: poll of one keypad or AUI address; the address byte follows.
//
// If the address is ours and a send is waiting, transmit it and wait for the panel to echo the sequence number.
// Otherwise another device replies on green, which the monitor task reads, and the panel's echo is drained here.
//
// Addresses 1, 2, 5 and 6 are AUI devices (source 0xF2); the rest are keypads (source 0xF6).
void VistaECP::dispatch_f6(const SendPacket &pkt_to_send) {
  uint8_t data[4];
  ReceivedPacket received_packet{};
  received_packet.type = 0;
  received_packet.payload[0] = 0xF6;

  // On a timeout data[0] is garbage, which could match our address and make us transmit into a window that never
  // opened.
  int rx_bytes =
      this->uart_read_bytes_event(vistabus_.uart_num, data, 1, pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue);
  if (rx_bytes != 1)
    return;

  // Notify the monitor task so it can read the corresponding expansion-bus packet.
  if (data[0] != 0 && vistabus_.monitor_rx_task_Handle != nullptr) {
    uint32_t val = 0xF6 << 8 | data[0];
    xTaskNotify(vistabus_.monitor_rx_task_Handle, val, eSetValueWithOverwrite);
  }

  received_packet.payload[1] = data[0];
  received_packet.size = 2;

  // Classify the source address: primary keypad vs. expansion device.
  if (received_packet.payload[1] == 1 || received_packet.payload[1] == 2 || received_packet.payload[1] == 5 ||
      received_packet.payload[1] == 6) {
    received_packet.source = 0xF2;  // primary keypad address range
  } else {
    received_packet.source = 0xF6;
  }

  xQueueSend(vistabus_.receiveQueue, &received_packet, pdMS_TO_TICKS(20));

  // Flush the trailing zero byte the panel appends after the address byte.
  this->uart_read_bytes_event(vistabus_.uart_num, &data[1], 1, pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue);

  if (this->req_to_send && data[0] == pkt_to_send.keypadaddress)  // ACK was for us
  {
    // The panel has granted us a transmit window — send the payload now.
    data[rx_bytes] = 0;
    // Counters for the stray bytes (see VistaBus::SendStats).
    auto &stats = vistabus_.send_stats;
    const uint32_t events_before = uxQueueMessagesWaiting(vistabus_.uartevtQueue);
    size_t bytes_before = 0;
    uart_get_buffered_data_len(vistabus_.uart_num, &bytes_before);
    const int sent = this->keypad_write(vistabus_.uart_num, pkt_to_send);

    // uart_write_bytes() returns once the frame is queued.  The longest frame, 27 bytes, takes 67.5 ms to go out, and
    // the panel cannot echo before that.
    constexpr uint32_t k_write_tx_done_wait_ms = 80;
    uart_wait_tx_done(vistabus_.uart_num, pdMS_TO_TICKS(k_write_tx_done_wait_ms));

    // Driving green can glitch yellow, which reads as stray bytes ahead of the echo.  The panel is silent while a
    // device replies, so drop them all.  Queue first: a byte landing in between then leaves an event with no data,
    // which the loop below passes over, not a byte with no event.
    const uint32_t events_after = uxQueueMessagesWaiting(vistabus_.uartevtQueue);
    size_t bytes_after = 0;
    uart_get_buffered_data_len(vistabus_.uart_num, &bytes_after);
    stats.sends++;
    stats.bytes_sent += sent > 0 ? sent : 0;
    stats.events_before += events_before;
    stats.stray_events += events_after > events_before ? events_after - events_before : 0;
    stats.stray_bytes += bytes_after > bytes_before ? bytes_after - bytes_before : 0;
    xQueueReset(vistabus_.uartevtQueue);
    uart_flush_input(vistabus_.uart_num);

    // Counted from the end of our transmission, so it only covers the panel's turnaround.  Together with the wait
    // above it must stay within what the event queue can absorb; see K_UART_EVENT_QUEUE_DEPTH.
    constexpr uint32_t k_sequence_echo_wait_ms = 30;
    // The last stray byte ends up to 2 ms after the flush and the echo comes at 6.4 ms, so
    // read on until the echo or the end of the wait.  The panel's next frame is about 60 ms away.
    const int64_t echo_deadline = esp_timer_get_time() + k_sequence_echo_wait_ms * 1000;
    int seen = 0;
    do {
      const int left_ms = static_cast<int>((echo_deadline - esp_timer_get_time()) / 1000);
      data[0] = 0;
      rx_bytes = left_ms <= 0 ? 0
                              : this->get_packet_event(&received_packet, data, 0, 1, vistabus_.uart_num,
                                                       pdMS_TO_TICKS(left_ms), vistabus_.uartevtQueue, sizeof(data));
      seen += rx_bytes;
    } while (rx_bytes && data[0] != pkt_to_send.sequence);
    const bool echoed = rx_bytes && data[0] == pkt_to_send.sequence;
    stats.late_bytes += echoed ? seen - 1 : seen;
    stats.no_echo += echoed ? 0 : 1;
    rx_bytes = seen;  // none at all, or some with no echo among them: told apart below
    if (rx_bytes) {
      if (data[0] == pkt_to_send.sequence) {
        // Panel echoed the correct sequence number — send acknowledged.
        this->req_to_send = false;
        this->pulse_marked = false;
        // The dispatcher advances this keypad's sequence for the next send.  Not for an AUI address: AUIManager keeps
        // its own, and an AUI echo could match a keypad's low nibble (1 and 17).
        if (received_packet.source != 0xF2) {
          received_packet.source = static_cast<int>(PacketType::KEYPAD_ECHO);
          received_packet.size = 1;
          xQueueSend(vistabus_.receiveQueue, &received_packet, pdMS_TO_TICKS(20));
        }
      }

      if (this->req_to_send) {
        // Received a byte but it wasn't our sequence number.
        ECP_LOGW(TAG, "Did not find expected byte in response of %d bytes.", rx_bytes);
        this->req_to_send = false;
      }
    } else {
      // No response at all — the panel may have missed our transmission.
      ECP_LOGW(TAG, "Did not receive any response bytes from panel.");
      this->req_to_send = false;
    }
  } else  // ACK was for another device — drain its response byte.
  {
    // The panel echoes the device's reply once it has been sent; see K_F6_ECHO_WAIT_MS.
    rx_bytes = this->uart_read_bytes_event(vistabus_.uart_num, data, 1, pdMS_TO_TICKS(K_F6_ECHO_WAIT_MS),
                                           vistabus_.uartevtQueue);
#ifdef ECP_BUS_DEBUG_LOG
    if (rx_bytes)  // single response byte from the addressed device
    {
      received_packet.payload[0] = data[0];
      received_packet.size = 1;
      xQueueSend(vistabus_.receiveQueue, &received_packet, pdMS_TO_TICKS(0));
    }
#endif
  }
}

// 0xF7: keypad display and status, a fixed K_F7_MESSAGE_LENGTH bytes including the header.
void VistaECP::dispatch_f7() {
  uint8_t data[K_F7_MESSAGE_LENGTH - 1];
  ReceivedPacket received_packet{};
  received_packet.type = 0;
  received_packet.payload[0] = 0xF7;

  int rx_bytes = this->get_packet_event(&received_packet, data, 1, K_F7_MESSAGE_LENGTH - 1, vistabus_.uart_num,
                                        pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue, sizeof(data));
  const bool f7_ok = valid_chksum(received_packet.payload, 0, rx_bytes + 1);
  received_packet.source = f7_ok ? 0xF7 : 0xCF;

  xQueueSend(vistabus_.receiveQueue, &received_packet, 0);
}

// Bytes after the third byte of an F8 frame, checksum included.
//
// For the status table sent to address 25 (19, 59, 99 or D9: the top two bits are a sequence) it is the whole byte:
// "F8 59 10" + 16 bytes.  For a phone module (4285 / 4286) it is only the upper half: "F8 20 30 C0 00 F8".  The phone
// module examples are from esphome-vistaECP, not seen on our panels.
static constexpr int f8_body_length(uint8_t address, uint8_t length) {
  constexpr uint8_t k_addr_mask = 0x3F;
  constexpr uint8_t k_phone_module = 0x20;
  return (address & k_addr_mask) == k_phone_module ? length >> 4 : length;
}
static_assert(f8_body_length(0x59, 0x10) == 16 && f8_body_length(0x99, 0x1C) == 28 && f8_body_length(0x59, 0x00) == 0 &&
                  f8_body_length(0x20, 0x30) == 3 && f8_body_length(0x20, 0x20) == 2,
              "F8 body lengths");

// 0xF8: status table for the device at address 25 (RIS / Total Connect), or phone module traffic.
//   F8, address, length, body, checksum
//
// In SE program mode the panel instead streams a fixed 32-byte block, queued as source 0xDD.
void VistaECP::dispatch_f8() {
  uint8_t data[K_RX_BUF_SIZE + 1];
  ReceivedPacket received_packet{};
  received_packet.type = 0;
  received_packet.payload[0] = 0xF8;
  int rx_bytes = 0;

  // ToDo: Consider if checksum is needed in following section
  if (this->legacy_programmode) {
    // In program mode the panel sends status as a single 33-byte packet rather
    // than the normal 4-byte parts used outside of program mode.
    received_packet.source = 0xDD;
    rx_bytes = this->get_packet_event(&received_packet, data, 1, 32, vistabus_.uart_num, pdMS_TO_TICKS(K_UART_DELAY),
                                      vistabus_.uartevtQueue, sizeof(data));
  } else {
    // Normal: read the address byte and length byte, then the body.
    rx_bytes =
        this->uart_read_bytes_event(vistabus_.uart_num, data, 2, pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue);
    if (rx_bytes == 2) {
      received_packet.payload[1] = data[0];  // expander address
      received_packet.payload[2] = data[1];  // body length
      const int want = f8_body_length(data[0], data[1]);

      // A zero-length frame ("F8 59 00") ends at its third byte with no checksum; see dispatch_f9().  Logged as "F8
      // 59", without the end byte.
      bool f8_ok;
      if (want == 0) {
        received_packet.size = 2;
        f8_ok = true;
      } else {
        rx_bytes = this->get_packet_event(&received_packet, data, 3, want, vistabus_.uart_num,
                                          pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue, sizeof(data));
        f8_ok = valid_chksum(received_packet.payload, 0, rx_bytes + 3);
      }
      if (f8_ok) {
        // Tagged only once the checksum passes, so the dispatcher can act
        // on the body (the zone-status record) without re-validating it.
        received_packet.source = 0xF8;

        // Forward to monitor task for expansion-bus correlation.
        uint32_t val = 0xF8 << 8 | received_packet.payload[1];
        if (vistabus_.monitor_rx_task_Handle != nullptr)
          xTaskNotify(vistabus_.monitor_rx_task_Handle, val, eSetValueWithOverwrite);
      } else {
        received_packet.source = 0xCF;  // checksum failure marker
      }

      xQueueSend(vistabus_.receiveQueue, &received_packet, pdMS_TO_TICKS(0));

      // After a zero-length frame the panel echoes the device's reply (19 after "F8 59 00").  Read it here so the
      // main loop does not take it for a header.
      if (want == 0) {
        const int echo = this->read_panel_echo_(K_ZERO_LEN_ECHO_WAIT_MS);
#ifdef ECP_BUS_DEBUG_LOG
        if (echo >= 0) {
          received_packet.payload[0] = static_cast<char>(echo);
          received_packet.size = 1;
          xQueueSend(vistabus_.receiveQueue, &received_packet, pdMS_TO_TICKS(0));
        }
#else
        (void) echo;
#endif
      }
      return;
    }
  }

  xQueueSend(vistabus_.receiveQueue, &received_packet, pdMS_TO_TICKS(0));
}

// Read the panel's echo on yellow of the first byte a device replied on green.  Zeros ahead of it are skipped: one
// arrives after a normal F9 frame, probably the end-of-frame byte.
// timeout_ms applies per byte.  Returns the echo, or -1 if the device did not answer.
int VistaECP::read_panel_echo_(int timeout_ms) {
  constexpr int k_max_leading_zeros = 2;
  uint8_t b = 0;
  for (int i = 0; i <= k_max_leading_zeros; i++) {
    if (this->uart_read_bytes_event(vistabus_.uart_num, &b, 1, pdMS_TO_TICKS(timeout_ms), vistabus_.uartevtQueue) != 1)
      return -1;
    if (b != 0)
      return b;
  }
  return -1;
}

// 0xF9: poll of the long-range radio (LRR), carrying Contact ID reports.
//   F9, address, length, body, checksum
//
// An emulated LRR answers inline, since the panel's window is too short for the receive queue.
void VistaECP::dispatch_f9() {
  uint8_t data[K_RX_BUF_SIZE + 1];
  ReceivedPacket received_packet{};
  received_packet.type = 0;
  received_packet.payload[0] = 0xF9;

  // Read the address byte and length byte.
  int rx_bytes =
      this->uart_read_bytes_event(vistabus_.uart_num, data, 2, pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue);
  if (rx_bytes == 2) {
    received_packet.payload[1] = data[0];  // RF receiver address
    received_packet.payload[2] = data[1];  // body length

    const int want = static_cast<int>(data[1]);

    // A zero-length frame ("F9 43 00") ends at its third byte, with no checksum to test.  Normally the length counts
    // the body and its checksum: "F9 43 02 53 6F".  Seen around LRR reporting during AC loss.
    //
    // The LRR answers it and the panel echoes the answer as after a status poll, so it is handled the same way,
    // except that an emulated LRR stays silent: what it should answer is unknown.
    bool f9_ok;
    if (want == 0) {
      received_packet.size = 2;
      f9_ok = true;
    } else {
      rx_bytes = this->get_packet_event(&received_packet, data, 3, want, vistabus_.uart_num,
                                        pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue, sizeof(data));
      f9_ok = valid_chksum(received_packet.payload, 0, rx_bytes + 3);
    }

    if (f9_ok) {
      received_packet.source = 0xF9;

      // Context for the monitor task: header, address and first body byte (0 for a zero-length frame).
      uint32_t val = 0xF9 << 16 | received_packet.payload[1] << 8 | received_packet.payload[3];
      if (vistabus_.monitor_rx_task_Handle != nullptr)
        xTaskNotify(vistabus_.monitor_rx_task_Handle, val, eSetValueWithOverwrite);

      // If we are emulating an LRR module, respond immediately — the panel
      // has a very short ACK window that cannot wait for the receive queue.
      if (vistabus_.LRRemulation && want > 0)
        this->quick_decode_f9_(received_packet.payload);
    } else {
      received_packet.source = 0xCF;
    }

    xQueueSend(vistabus_.receiveQueue, &received_packet, pdMS_TO_TICKS(0));

    // The panel echoes only after a status request (53) and a zero-length frame.  Waiting after a report (48, 4E, 52,
    // 58) would discard the break that ends the frame, and with it the timing of an FA/FB poll right behind it: its
    // 2400-baud first byte would be read at 4800 (FB as 9E, FA as 98) and the poll missed.
    const bool expect_echo = want == 0 || static_cast<uint8_t>(received_packet.payload[3]) == K_F9_STATUS_REQUEST;
    if (received_packet.source == 0xF9 && expect_echo) {
      const int echo = this->read_panel_echo_(want == 0 ? K_ZERO_LEN_ECHO_WAIT_MS : K_F9_ECHO_WAIT_MS);
#ifdef ECP_BUS_DEBUG_LOG
      if (echo >= 0) {
        received_packet.payload[0] = static_cast<char>(echo);
        received_packet.size = 1;
        xQueueSend(vistabus_.receiveQueue, &received_packet, pdMS_TO_TICKS(0));
      }
#else
      (void) echo;
#endif
    }
  }
}

// Answer an F9 poll as the emulated LRR, inside the panel's reply window.
//   53           status request: 6-byte status frame from address with bit 6 set
//   48 / 52 / 58 report: the address byte alone, as an acknowledgment
void VistaECP::quick_decode_f9_(const char *cbuf) {
  // For timing, must handle 0xF9 packet here if emulating rather than through queues in vistaalarm process.
  char response[6];
  if (cbuf[3] == 0x53)
  // F9 83 02 53 2F
  // C3 04 00 60 00 D9
  {
    response[0] = cbuf[1] + 0x40;
    response[1] = 0x04;
    response[2] = 0;
    response[3] = 0;
    response[4] = 0;
    response[5] = (((0x0F - (response[0] >> 4)) & 0x0F) << 4) | 0x09;
    uart_write_bytes(vistabus_.uart_num, response, 6);
  } else if (cbuf[3] == 0x48 || cbuf[3] == 0x52 || cbuf[3] == 0x58) {
    uart_write_bytes(vistabus_.uart_num, &cbuf[1], 1);  // echo address byte as ACK
  }
}

// 0xFB: poll of the RF receiver.
//   FB, address bit, sequence, type, checksum
//
// Type F1 asks for a sensor message; 60, 81 and 82 are supervision queries.
void VistaECP::dispatch_fb() {
  uint8_t data[K_FB_MESSAGE_LENGTH + 1];
  ReceivedPacket received_packet{};
  received_packet.type = 0;
  received_packet.payload[0] = 0xFB;

  int rx_bytes = this->get_packet_event(&received_packet, data, 1, K_FB_MESSAGE_LENGTH - 1, vistabus_.uart_num,
                                        pdMS_TO_TICKS(K_UART_DELAY), vistabus_.uartevtQueue, sizeof(data));
  const bool fb_ok = valid_chksum(received_packet.payload, 0, rx_bytes + 1);
  if (fb_ok) {
    // Notify the monitor task with a summary of this FB packet.
    uint32_t val = 0xFB << 16 | received_packet.payload[1] << 8 | received_packet.payload[3];
    if (vistabus_.monitor_rx_task_Handle != nullptr)
      xTaskNotify(vistabus_.monitor_rx_task_Handle, val, eSetValueWithOverwrite);

    // Answer now; the reply window closes before the receive queue is read.
    if (vistabus_.RFRemulation)
      this->quick_decode_fb_(received_packet.payload);

    received_packet.source = 0xFB;
  } else {
    received_packet.source = 0xCF;
  }

  xQueueSend(vistabus_.receiveQueue, &received_packet, pdMS_TO_TICKS(0));
}

// Answer an FB poll as the emulated RF receiver, inside the panel's reply window.
//
// F1: send the message at the head of deviceMsgQueue, 7 bytes:
//   address, sequence (54 after a poll sequence of 20, else 51), 20-bit serial in 3 bytes with bit 7 of the first
//   set, status byte, checksum
//
// 60 / 81 / 82: address, sequence, receiver model (05 = 5881ENH), checksum
void VistaECP::quick_decode_fb_(const char *cbuf) {
  // For timing, must handle 0xFB packet here if emulating rather than through queues in vistaalarm process.
  uint8_t type = cbuf[3];
  // 0xF1 - response to request, 0x80 - retry, 0x60 or 0x81 supervision, 0x82 supervision w/ type response
  if (type == 0xF1) {
    // The panel sends F1 only in answer to a nudge of ours, sent when the queue was not empty, so this returns at
    // once.  The short wait is insurance; a longer one would only hold up this task's UART events.
    constexpr uint32_t k_f1_grant_queue_wait_ms = 25;
    // Reply only if a message was dequeued: the defaults make a valid frame for serial 0.
    DeviceMsg rf_msg{};
    if (xQueueReceive(vistabus_.deviceMsgQueue, &rf_msg, pdMS_TO_TICKS(k_f1_grant_queue_wait_ms)) == pdPASS) {
      uint8_t seq = cbuf[2];
      char lcbuf[7];
      uint8_t exp_seq = (seq == 0x20 ? 0x54 : 0x51);  // alternate sequence numbers
      lcbuf[0] = vistabus_.emulated_rf_receiver.address;
      lcbuf[1] = exp_seq;
      lcbuf[2] = rf_msg.source >> 16 | 0x80;  // serial bits 19:16 in low nibble; bit 7 = valid-sensor flag
      lcbuf[3] = rf_msg.source >> 8 & 0xFF;   // serial bits 15:8
      lcbuf[4] = rf_msg.source & 0xFF;        // serial bits 7:0
      lcbuf[5] = rf_msg.msg;                  // fault/loop status byte
      lcbuf[6] = calc_chksum_two(lcbuf, 0, 6);
      uart_write_bytes(vistabus_.uart_num, lcbuf, 7);
    }
  } else if (type == 0x60 || type == 0x81 || type == 0x82) {
    // Supervision query — respond with receiver presence and model ID.
    uint8_t seq = cbuf[2];
    char lcbuf[4];
    uint8_t exp_seq = (seq == 0x20 ? 0x24 : 0x21);
    lcbuf[0] = vistabus_.emulated_rf_receiver.address;
    lcbuf[1] = exp_seq;
    lcbuf[2] = 0x05;  // 5881ENL = 3, 5881ENH = 5
    lcbuf[3] = calc_chksum_two(lcbuf, 0, 3);
    uart_write_bytes(vistabus_.uart_num, lcbuf, 4);
  }
}

// SE status packet, sent at 2400 baud and queued as source 0xDD.
void VistaECP::dispatch_legacy_status_packet(uint8_t header) {
  uint8_t data[6];
  ReceivedPacket received_packet{};
  received_packet.type = 0;
  received_packet.payload[0] = header;

  vistabus_.set_baud_fast(false);
  int rx_bytes = this->get_packet_event(&received_packet, data, 1, 4, vistabus_.uart_num, pdMS_TO_TICKS(K_UART_DELAY),
                                        vistabus_.uartevtQueue, sizeof(data));
  received_packet.source = 0xDD;
  vistabus_.set_baud_fast(true);

  xQueueSend(vistabus_.receiveQueue, &received_packet, 0);

  // Update the program-mode flag from bit 6 of the third body byte (data[2]).
  // Exclude the 0xFE and 0xFF status bytes which don't carry this information.
  if ((header != 0xFE && header != 0xFF) && rx_bytes == 4) {
    this->legacy_programmode = data[2] & 0x40;
  }
}

// 0xFE: zone programming frame.
//
// Seen on a Vista-20P (10.23) after the key that accepts input type "Aux Wire" for a zone, or that confirms deleting
// such a zone:
//   [0]   FE
//   [1]   00 or 15, meaning unknown
//   [2]   length of the rest, checksum included
//   [3..] body and checksum; "01 32 03 F8 CF" for zone 42, where the 16-bit value is 0x350 + 4 * zone
//
// Recognized so that it is not taken for corruption, and so that a value byte such as F8 is not taken for a header.
void VistaECP::dispatch_fe() {
  uint8_t data[K_RX_BUF_SIZE + 1];
  ReceivedPacket received_packet{};
  received_packet.type = 0;
  received_packet.payload[0] = static_cast<char>(0xFE);

  this->get_packet_event(&received_packet, data, 1, 2, vistabus_.uart_num, pdMS_TO_TICKS(K_UART_DELAY),
                         vistabus_.uartevtQueue, sizeof(data));
  if (received_packet.size == 3) {
    const int want = static_cast<uint8_t>(received_packet.payload[2]);
    if (want > 0 && want <= static_cast<int>(sizeof(received_packet.payload)) - 3) {
      this->get_packet_event(&received_packet, data, 3, want, vistabus_.uart_num, pdMS_TO_TICKS(K_UART_DELAY),
                             vistabus_.uartevtQueue, sizeof(data));
      if (received_packet.size == want + 3 && valid_chksum(received_packet.payload, 0, received_packet.size)) {
        received_packet.source = static_cast<int>(PacketType::ZONE_PROGRAMMING);
        xQueueSend(vistabus_.receiveQueue, &received_packet, pdMS_TO_TICKS(0));
        return;
      }
    }
  }

  for (int i = 0; i < received_packet.size; i++)
    this->note_unrecognized_byte(static_cast<uint8_t>(received_packet.payload[i]));
}

void VistaECP::note_unrecognized_byte(uint8_t b) {
  this->flush_unrecognized(false);  // a run that ended a while ago stays separate
  if (b == 0 && this->unrecognized_.size == 0)
    return;
  // A run longer than the payload is cut short, but is still one run.
  if (this->unrecognized_.size < static_cast<int>(sizeof(this->unrecognized_.payload)))
    this->unrecognized_.payload[this->unrecognized_.size++] = static_cast<char>(b);
  this->unrecognized_last_us_ = esp_timer_get_time();
}

void VistaECP::flush_unrecognized(bool force) {
  auto &run = this->unrecognized_;
  if (run.size == 0 || (!force && esp_timer_get_time() - this->unrecognized_last_us_ < K_UNRECOGNIZED_GAP_US))
    return;
  // Drop the frame-end zeros.  The first byte is never zero, so one always remains.
  while (run.size > 1 && run.payload[run.size - 1] == 0)
    run.size--;
  run.type = 0;
  run.source = static_cast<int>(PacketType::UNRECOGNIZED);
  xQueueSend(vistabus_.receiveQueue, &run, pdMS_TO_TICKS(0));
  run = ReceivedPacket{};
}

// Enqueue a single-byte debug/unknown-header packet so the application can log it.
// type 0 = from the primary UART; type 1 = from the monitor (expansion-bus) UART.
void VistaECP::dispatch_debug(uint8_t header, uint8_t type) {
  ReceivedPacket received_packet{};
  received_packet.type = type;
  received_packet.payload[0] = header;
  received_packet.size = 1;
  xQueueSend(vistabus_.receiveQueue, &received_packet, pdMS_TO_TICKS(20));
}

// --- track_write_attempts — ACK failure watchdog ---

// Called on every loop of rx_tx_task.  If a marked pulse is not answered by an F6 poll within K_PULSE_ACK_TIMEOUT_US,
// clear pulse_marked so it is sent again; give up on the send after 10 misses in a row.
void VistaECP::track_write_attempts() {
  if (this->req_to_send && this->pulse_marked &&
      (esp_timer_get_time() - this->pulse_mark_time > K_PULSE_ACK_TIMEOUT_US)) {
    this->ack_failures_++;
    this->pulse_marked = false;  // allow another pulse mark attempt
  }

  if (this->ack_failures_ == 10) {
    ECP_LOGW(TAG, "Failure to receive F6 ACK after 10 successive pulse marks.  Giving up.");
    this->req_to_send = false;
    this->ack_failures_ = 0;
  }

  if (!this->req_to_send) {
    this->ack_failures_ = 0;
    this->pulse_marked = false;
  }
}

// --- Monitor UART handlers: replies on the green wire ---
// 'val' is the context word that rx_tx_task sent for the poll, and 'header' the first byte read from green.  Stray
// bytes can come first, so each handler skips ahead to the start of the reply.

// Reply to an F6 poll, from a keypad or AUI device.  val is [F6][address].
void VistaECP::dispatch_ext_f6(uint32_t val, uint8_t header) {
  uint8_t data[48];
  ReceivedPacket rcvd_ext_pkt{};
  rcvd_ext_pkt.type = 1;  // 1 = from monitor/expansion UART
  int rx_bytes = 0;
  uint8_t n = 0;
  data[0] = header;

  // Find the reply: an address byte whose low nibble is the polled address, then a plausible length.  Bytes ahead of
  // it (mark pulses, or the tail of an earlier exchange) are skipped.  After an implausible length the scan resumes
  // from that byte.  If no reply is found, the rest is left for the next read.
  const uint8_t want = static_cast<uint8_t>(val & 0x0F);
  uint8_t len = 0;
  for (;;) {
    while ((data[0] & 0x0F) != want) {
      if (n >= K_MONITOR_F6_SYNC_MAX_SKIP ||
          uart_read_bytes(vistabus_.ext_uart_num, data, 1, pdMS_TO_TICKS(K_UART_DELAY)) != 1)
        return;
      n++;
    }
    rcvd_ext_pkt.payload[0] = data[0];  // candidate address byte

    // Read the length byte.  On a short read data[0] still holds the
    // address byte, which must not then be used as the body length.
    if (uart_read_bytes(vistabus_.ext_uart_num, data, 1, pdMS_TO_TICKS(150)) != 1)
      return;
    len = data[0];
    if (len > 0 && len <= K_F6_REPLY_MAX_LEN)
      break;
    if (++n >= K_MONITOR_F6_SYNC_MAX_SKIP)
      return;
    // data[0] now holds the bad length byte; test it as the next candidate.
  }
  rcvd_ext_pkt.payload[1] = static_cast<char>(len);  // body length

  this->get_packet(&rcvd_ext_pkt, data, 2, static_cast<int>(static_cast<uint8_t>(rcvd_ext_pkt.payload[1])),
                   vistabus_.ext_uart_num, pdMS_TO_TICKS(150), sizeof(data));

  // Classify source the same way as the primary F6 handler.
  if (static_cast<uint8_t>(val) == 1 || static_cast<uint8_t>(val) == 2 || static_cast<uint8_t>(val) == 5 ||
      static_cast<uint8_t>(val) == 6) {
    rcvd_ext_pkt.source = 0xF2;
  } else {
    rcvd_ext_pkt.source = 0xF6;
  }

  xQueueSend(vistabus_.receiveQueue, &rcvd_ext_pkt, pdMS_TO_TICKS(0));
}

// Reply of the RIS device or phone module to an F8 frame.
// Only logged in ECP_BUS_DEBUG_LOG mode; the body content is not currently decoded.
void VistaECP::dispatch_ext_f8(uint32_t val, uint8_t header) {
  uint8_t data[2];
  ReceivedPacket rcvd_ext_pkt{};
  rcvd_ext_pkt.type = 1;
  int rx_bytes = 0;
  uint8_t n = 0;
  data[0] = header;

  // Compare the low six bits only: the top two are a sequence field, so 19, 59, 99 and D9 are one device.
  constexpr uint8_t k_addr_mask = 0x3F;
  while ((data[0] & k_addr_mask) != (static_cast<uint8_t>(val) & k_addr_mask) && n < K_MONITOR_SYNC_MAX_SKIP) {
    rx_bytes = uart_read_bytes(vistabus_.ext_uart_num, data, 1, pdMS_TO_TICKS(K_UART_DELAY));
    n++;
  }

#ifdef ECP_BUS_DEBUG_LOG
  // Logged as RIS: the reply comes from the device the F8 table is sent to.
  // One byte, so PacketDispatcher::handle_f8_status_() ignores it.
  rcvd_ext_pkt.source = 0xF8;
  rcvd_ext_pkt.payload[0] = data[0];
  rcvd_ext_pkt.size = 1;
  xQueueSend(vistabus_.receiveQueue, &rcvd_ext_pkt, pdMS_TO_TICKS(0));
#endif
}

// LRR reply to an F9 poll.  val is [F9][address][first body byte].
void VistaECP::dispatch_ext_f9(uint32_t val, uint8_t header) {
  uint8_t data[7];
  ReceivedPacket rcvd_ext_pkt{};
  rcvd_ext_pkt.type = 1;
  int rx_bytes = 0;
  uint8_t n = 0;
  data[0] = header;

  // Compare the low six bits only: the top two are a sequence the LRR sets for itself (43, 83 and 03 all answer a
  // poll to 43).
  constexpr uint8_t k_addr_mask = 0x3F;
  const uint8_t addr = static_cast<uint8_t>(val >> 8) & k_addr_mask;
  while ((data[0] & k_addr_mask) != addr && n < K_MONITOR_SYNC_MAX_SKIP) {
    rx_bytes = uart_read_bytes(vistabus_.ext_uart_num, data, 1, pdMS_TO_TICKS(K_UART_DELAY));
    n++;
  }

  rcvd_ext_pkt.payload[0] = data[0];
  rcvd_ext_pkt.source = 0xF9;

  if (static_cast<uint8_t>(val) == 0x53) {
    // Command 0x53: capture the 5-byte reply body and forward to the application.
    this->get_packet(&rcvd_ext_pkt, data, 1, 5, vistabus_.ext_uart_num, pdMS_TO_TICKS(25), sizeof(data));
    xQueueSend(vistabus_.receiveQueue, &rcvd_ext_pkt, pdMS_TO_TICKS(0));
    return;
  }
#ifdef ECP_BUS_DEBUG_LOG
  // Other commands: log the single-byte address for debug purposes.
  rcvd_ext_pkt.size = 1;
  xQueueSend(vistabus_.receiveQueue, &rcvd_ext_pkt, pdMS_TO_TICKS(0));
#endif

  // After a zero-length frame, more bytes follow the LRR's one-byte answer; see K_LRR_ZERO_LEN_TAIL_FIRST_MS.  Read
  // them here so they cannot misalign the next reader.  Their meaning is not known.
  if (static_cast<uint8_t>(val) == 0x00) {
    ReceivedPacket tail{};
    tail.type = 1;
    tail.source = 0xF9;
    int wait_ms = K_LRR_ZERO_LEN_TAIL_FIRST_MS;
    uint8_t b = 0;
    while (tail.size < K_LRR_ZERO_LEN_TAIL_MAX_BYTES &&
           uart_read_bytes(vistabus_.ext_uart_num, &b, 1, pdMS_TO_TICKS(wait_ms)) == 1) {
      tail.payload[tail.size++] = static_cast<char>(b);
      wait_ms = K_UART_DELAY;
    }
#ifdef ECP_BUS_DEBUG_LOG
    if (tail.size > 0)
      xQueueSend(vistabus_.receiveQueue, &tail, pdMS_TO_TICKS(0));
#endif
  }
}

// Reply to an FA poll.  val is [FA][address][type]; the address is 0 if the poll named no known device.
//
// Type F1: a zone report from the polled expander, forwarded only if its address turns up.  An SE expander's report
// is 5 bytes too; a real 4219 on an SE panel sent the checksum every time.
// Relay commands: the reply is only logged; see expander_map.h.
// Other types: a status reply, which starts with F0 or F4 and does not name the expander.
void VistaECP::dispatch_ext_fa(uint32_t val, uint8_t header, bool legacy) {
  uint8_t data[7];
  ReceivedPacket rcvd_ext_pkt{};
  rcvd_ext_pkt.type = 1;
  int rx_bytes = 0;
  data[0] = header;

  if (static_cast<uint8_t>(val) == 0xF1)  // Incoming zone data from Expander
  {
    // An SE panel has a single expander.
    const uint8_t req_addr = legacy ? esphome::alarm_panel::K_SE_EXPANDER_ADDRESS : static_cast<uint8_t>(val >> 8);
    if (req_addr == 0)
      return;

    // Noise can come ahead of the reply while the expander starts up: skip up to four bytes, but let at most two
    // reads time out.
    uint8_t n = 0;
    while (data[0] != req_addr && n < (legacy ? 2 : 4)) {
      rx_bytes = uart_read_bytes(vistabus_.ext_uart_num, data, 1, pdMS_TO_TICKS(K_UART_DELAY));
      n += (!legacy && rx_bytes <= 0) ? 2 : 1;
      // Another poll is already pending, so the next bytes belong to it (see dispatch_ext_fb()).  Not on SE, where
      // notifications also mark line breaks.
      if (!legacy && rx_bytes <= 0 && ulTaskNotifyValueClear(nullptr, 0) != 0)
        break;
    }

    // No address byte, so no reply to read.
    if (data[0] != req_addr) {
      ECP_LOGD(TAG, "Expander %d: no usable reply to zone poll (first byte 0x%02X, last 0x%02X)", req_addr, header,
               data[0]);
      return;
    }

    rcvd_ext_pkt.payload[0] = data[0];
    int start = 1;
    // SE: sequence byte, two body bytes and the checksum.
    int body_len = legacy ? 4 : 3;
    if (!legacy) {
      // The sequence byte says how much follows; see expander_map.h.  Reading
      // the longer form for a short reply would take the next device's bytes.
      if (this->get_packet(&rcvd_ext_pkt, data, 1, 1, vistabus_.ext_uart_num, pdMS_TO_TICKS(K_UART_DELAY),
                           sizeof(data)) != 1)
        return;
      start = 2;
      if ((data[0] & 0xF0) == esphome::alarm_panel::K_EXPANDER_SHORT_REPLY)
        body_len = 1;
    }
    int res = this->get_packet(&rcvd_ext_pkt, data, start, body_len, vistabus_.ext_uart_num,
                               pdMS_TO_TICKS(K_UART_DELAY), sizeof(data));
    if (res > 0) {
      rcvd_ext_pkt.source = 0xFA;
      xQueueSend(vistabus_.receiveQueue, &rcvd_ext_pkt, pdMS_TO_TICKS(10));
    }
  } else if (esphome::alarm_panel::is_relay_command(static_cast<uint8_t>(val))) {
    rx_bytes = uart_read_bytes(vistabus_.ext_uart_num, data + 1, 4, pdMS_TO_TICKS(K_UART_DELAY));
    for (int i = 0; i <= rx_bytes; i++)
      ECP_LOGD(TAG, "Relay module reply [%d]: %02X", i, data[i]);
  } else {
    // Non-zone-data FA packet: sync to the start byte, then read the body.
    const auto is_start = [legacy](uint8_t value) {
      return legacy ? value == 0xF0 : esphome::alarm_panel::is_expander_status_start(value);
    };
    uint8_t n = 0;
    while (!is_start(data[0]) && n < (legacy ? 2 : 4)) {
      rx_bytes = uart_read_bytes(vistabus_.ext_uart_num, data, 1, pdMS_TO_TICKS(K_UART_DELAY));
      n += (!legacy && rx_bytes <= 0) ? 2 : 1;
      if (!legacy && rx_bytes <= 0 && ulTaskNotifyValueClear(nullptr, 0) != 0)
        break;
    }

    // No start byte, so no reply to read.  An SE panel still forwards what it
    // got, for the log.
    if (!legacy && !is_start(data[0])) {
      ECP_LOGD(TAG, "Expander status poll: no usable reply (first byte 0x%02X, last 0x%02X)", header, data[0]);
      return;
    }

    rcvd_ext_pkt.payload[0] = data[0];
    this->get_packet(&rcvd_ext_pkt, data, 1, 4, vistabus_.ext_uart_num, pdMS_TO_TICKS(50), sizeof(data));
    rcvd_ext_pkt.source = 0xFA;
    xQueueSend(vistabus_.receiveQueue, &rcvd_ext_pkt, pdMS_TO_TICKS(0));
  }
}

// RF receiver reply to an FB poll.  val is [FB][address bit][type]: F1 for zone data, anything else for a status
// reply.  Forwarded only if the receiver's address byte turns up.
void VistaECP::dispatch_ext_fb(uint32_t val, uint8_t header) {
  uint8_t data[K_RF_ZONE_MESSAGE_LENGTH + 1];
  ReceivedPacket rcvd_ext_pkt{};
  rcvd_ext_pkt.type = 1;
  int rx_bytes = 0;
  uint8_t n = 0;
  data[0] = header;

  // Map the one-hot bit-mask in val[15:8] to a receiver bus address.
  uint8_t req_addr = 99;
  switch (static_cast<uint8_t>(val >> 8)) {
    case 0x01:
      req_addr = 7;
      break;
    case 0x02:
      req_addr = 0;
      break;
    case 0x04:
      req_addr = 1;
      break;
    case 0x08:
      req_addr = 2;
      break;
    case 0x10:
      req_addr = 3;
      break;
    case 0x20:
      req_addr = 4;
      break;
    case 0x40:
      req_addr = 5;
      break;
    case 0x80:
      req_addr = 6;
      break;
    default:
      break;
  }

  // Sync to the expected receiver address byte.
  while (data[0] != req_addr && n < K_MONITOR_SYNC_MAX_SKIP) {
    rx_bytes = uart_read_bytes(vistabus_.ext_uart_num, data, 1, pdMS_TO_TICKS(K_UART_DELAY));
    n++;
    // Nothing buffered and another poll is already pending: this one went unanswered, and the next bytes belong to
    // the other.  Clearing no bits only peeks at the notification.
    if (rx_bytes <= 0 && ulTaskNotifyValueClear(nullptr, 0) != 0)
      break;
  }

  // No address byte, so no reply.  An F1 can go unanswered: a mark pulse sent one bit late puts its start bit in
  // address 0's slot, and the panel polls a receiver that never asked.
  if (data[0] != req_addr)
    return;

  rcvd_ext_pkt.payload[0] = data[0];

  if ((val & 0xFF) == 0xF1)  // Incoming zone data from RF Receiver
  {
    // Zone data: read the full RF zone message body.
    int res = this->get_packet(&rcvd_ext_pkt, data, 1, K_RF_ZONE_MESSAGE_LENGTH - 1, vistabus_.ext_uart_num,
                               pdMS_TO_TICKS(K_UART_DELAY), sizeof(data));
    if (res > 0) {
      rcvd_ext_pkt.source = 0xFB;
      xQueueSend(vistabus_.receiveQueue, &rcvd_ext_pkt, pdMS_TO_TICKS(20));
    }
  } else  // Response to FB poll command — read 3-byte body.
  {
    this->get_packet(&rcvd_ext_pkt, data, 1, 3, vistabus_.ext_uart_num, pdMS_TO_TICKS(K_UART_DELAY), sizeof(data));
    rcvd_ext_pkt.source = 0xFB;
    xQueueSend(vistabus_.receiveQueue, &rcvd_ext_pkt, pdMS_TO_TICKS(0));
  }
}
