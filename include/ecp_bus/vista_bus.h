// Copyright (C) 2020 Alain Turbide
// Copyright (C) 2025-2026 Tim Pletcher
//
// This file is part of honeywell-ecp-bus, taken from esphome-vistaECP-idf and derived from esphome-vistaECP
// (https://github.com/Dilbert66/esphome-vistaECP).
//
// Licensed under the GNU Lesser General Public License v2.1.
// See COPYING.LESSER in the project root for details.

#pragma once

#include <atomic>

// VistaBus connects to the ECP bus of an Ademco Vista panel through one or two UARTs.
//
// rx_tx_task owns the primary UART: it reads the panel (yellow), answers its polls and sends (green).  The optional
// monitor_rx_task reads green on a second UART, to hear keypads, touchscreens, expanders and RF receivers.
//
// The application talks to both through FreeRTOS queues: read_packet() for what was received, write() and
// writedirect() for sends, set_zone_status_bit() and send_rf_msg() for the emulated devices.
//
// Written by Tim Pletcher.

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "hal/uart_ll.h"
#include "esp_clk_tree.h"
#include "esp_private/periph_ctrl.h"
#include "soc/soc_caps.h"

#include <vector>
#include <memory>
#include "ecp_log.h"
#include "helper_structs.h"
#include "helper_funcs.h"
#include "constants.h"

// Select the ECP protocol implementation at compile time.
// Vista20P handles modern 20P-series panels; VistaSE handles older SE-series panels.
#ifndef LEGACY_SE_PROTOCOL
class Vista20P;
#else
class VistaSE;
#endif

class VistaBus {
 public:
  VistaBus();
  ~VistaBus();

  // Initialize the primary UART (uartnum/rxpin/txpin) and optionally a
  // second monitor-only UART (extuartnum/monitorpin) for expansion-bus traffic.
  void begin(int uartnum, int rxpin, int txpin, int extuartnum = -1, int monitorpin = -1);

  // Match the receive inversion to the interface hardware: true (the default) if the GPIO follows the bus wire, false
  // if the receive path inverts, as a transistor stage does.  TX is always inverted, so the line driver stays off
  // while idle.  Call before begin().
  void set_line_inversion(bool invert_rx, bool invert_monitor) {
    invert_rx_ = invert_rx;
    invert_monitor_ = invert_monitor;
  }

  // Level and edges of the bus wire itself, whatever invert_rx says about the GPIO.
  bool rx_bus_high() const { return (gpio_get_level(rx_pin) != 0) == invert_rx_; }
  gpio_int_type_t rx_bus_rising_edge() const { return invert_rx_ ? GPIO_INTR_POSEDGE : GPIO_INTR_NEGEDGE; }
  gpio_int_type_t rx_bus_falling_edge() const { return invert_rx_ ? GPIO_INTR_NEGEDGE : GPIO_INTR_POSEDGE; }

  // What arrives on Yellow while we drive Green.  Counts only, never the
  // bytes.  Written by rx_tx_task in dispatch_f6(), for the owner to
  // read and clear if it wants them.
  struct SendStats {
    std::atomic<uint32_t> sends{0};
    std::atomic<uint32_t> bytes_sent{0};
    std::atomic<uint32_t> events_before{0};  // already queued before the send: not caused by it
    std::atomic<uint32_t> stray_events{0};   // UART events (bytes and breaks) during the send
    std::atomic<uint32_t> stray_bytes{0};    // bytes during the send
    std::atomic<uint32_t> late_bytes{0};     // bytes after the send, ahead of the echo
    std::atomic<uint32_t> no_echo{0};        // sends the panel didn't echo
  };
  SendStats send_stats;

  // Signal both tasks to shut down and wait for them to exit before deleting
  // the UART drivers.  Returns true when the shutdown is complete.
  bool stop();

  // Suspend and resume both tasks around OTA writes, which disable the flash cache.
  void suspend_monitor() {
    if (monitor_rx_task_Handle) {
      vTaskSuspend(monitor_rx_task_Handle);
      taskYIELD();
    }
  }
  void suspend_rx_tx() {
    if (rx_tx_task_Handle) {
      vTaskSuspend(rx_tx_task_Handle);
      taskYIELD();
    }
  }
  void resume_tasks() {
    if (rx_tx_task_Handle)
      vTaskResume(rx_tx_task_Handle);
    if (monitor_rx_task_Handle)
      vTaskResume(monitor_rx_task_Handle);
  }

  // Queue keys for transmission (type 1; translated to ECP key codes).
  bool write(const char *data_to_write, int size, int keypadaddress, int sequence);

  // Queue a pre-encoded hex payload for direct transmission without further
  // protocol encoding.  type=0 bypasses the normal encoding path.
  bool writedirect(const char *hex_data_to_write, int size, int keypadaddress, int sequence);

  // Unblock a task waiting in read_packet(), from any task.  It gets an empty
  // packet of type -1.
  void wake_receiver();

  // Returns true if a valid panel data frame was received within the last 30 s.
  bool connected() const;

  // Take one packet from receiveQueue.  Waits for one if with_delay is true, else returns false when there is none.
  bool read_packet(char *data, int &len, int &type, int &src, bool with_delay = false);

  // Enable / disable emulation of a Long-Range Radio (LRR) reporting module.
  void emulate_lrr(bool enabled);

  // Register a zone number so the bus driver will emulate the zone-expander
  // module that owns that zone.
  void add_emulated_expander(uint8_t zone);

  // Enable emulation of an RF receiver at the given keybus address.
  void emulate_rfr(uint8_t address);

  // Set or clear the status bit (zone open/closed) for a zone on its emulated
  // expander and notify the panel via the deviceMsgQueue.
  void set_zone_status_bit(uint8_t zone, bool open);

  // Forward an RF sensor message (identified by serial number and message
  // byte) to the panel through the emulated RF receiver.
  void send_rf_msg(uint32_t serial, uint8_t msg);

  // True while a keypad or AUI write is still waiting for its turn on the bus.
  bool send_pending() const;

  // True while an expander or RF message waits for the panel.  It is the only way the panel learns the state of that
  // zone, so optional traffic should check this and hold back.
  bool device_msg_pending() const { return deviceMsgQueue != nullptr && uxQueueMessagesWaiting(deviceMsgQueue) > 0; }

  // --- Queues ---
  // uartevtQueue: events from the UART driver, for rx_tx_task.
  // sendQueue: packets to transmit.
  // receiveQueue: decoded packets, for read_packet().
  // rf_direct_queue: sensor messages from the CC1101, for the direct path to Home Assistant.
  // deviceMsgQueue: messages from emulated devices, each waiting for the panel to poll that device.  The address is
  // the expander's (7-11, or 1 on SE) with a zone number as source, or the RF receiver's with a sensor serial.
  //
  // The poll handlers take the head of deviceMsgQueue without checking its address.  That is safe: only rx_tx_task
  // dequeues, it nudges for the head message, one nudge at a time, and the panel sends an F1 poll only in answer to a
  // nudge.
  QueueHandle_t uartevtQueue;
  QueueHandle_t sendQueue;
  QueueHandle_t receiveQueue;
  QueueHandle_t deviceMsgQueue;
  QueueHandle_t rf_direct_queue;

  // Task handles used to track task lifecycle; set to nullptr on exit so
  // stop() can detect when each task has finished.
  TaskHandle_t rx_tx_task_Handle;
  TaskHandle_t monitor_rx_task_Handle;

  uart_port_t uart_num;      // Primary UART (keypad RX+TX).
  uart_port_t ext_uart_num;  // Secondary (monitor) UART for expansion-bus traffic.
  gpio_num_t rx_pin;         // Primary UART RX gpio.

  // --- Fast baud switching for FA/FB polls ---
  // Their first byte comes at 2400 and the rest at 4800, with about one bit time (208 us) between.  If the switch is
  // late, the next byte reads shifted by a bit (02 as 81).  uart_set_baudrate() looks up the clock on every call,
  // which is too slow, so cache_baud_clock() does that once.
  uint32_t baud_sclk_freq{0};

  // False makes set_baud_fast() use the slower driver call.
  bool baud_fast_valid{false};

  // One value serves both UARTs: init_uart_() gives them the same clock source.

  // No task can preempt rx_tx_task, so a critical section only has to keep interrupts out of the switch.
  portMUX_TYPE baud_mux = portMUX_INITIALIZER_UNLOCKED;

  // Resolve the UART source-clock frequency.  Called once from begin(), when
  // nothing is time-critical.
  void cache_baud_clock();

  // Switch a UART between 4800 ('standard') and 2400 baud using the cached clock.  Runs from IRAM: a cache miss would
  // eat into the margin.  IRAM_ATTR belongs on this declaration only.
  void IRAM_ATTR set_baud_fast(uart_port_t port, bool standard);

  // Convenience overload for the primary keypad UART, which is what almost
  // every call site means.
  inline void set_baud_fast(bool standard) { set_baud_fast(uart_num, standard); }

  bool LRRemulation;  // True when an LRR module is being emulated.
  bool EXPemulation;  // True when at least one zone-expander is being emulated.
  bool RFRemulation;  // True when an RF receiver is being emulated.

  // An emulated zone expander, one bit per zone.  Both bytes go in the F7 reply.
  //   zone_status_bits: set = open
  //   supervision_bits: cleared = enrolled, end-of-line resistor OK
  struct EmulatedExpander {
    uint8_t address{0};
    char zone_status_bits{0};
    char supervision_bits{0xFF};
  };

  std::vector<EmulatedExpander> emulated_expanders{};

  // Look up an emulated expander by its keybus address; returns nullptr if
  // no expander with that address has been registered.
  EmulatedExpander *get_expander(uint8_t address);

  EmulatedRFReceiver emulated_rf_receiver;

 private:
// The protocol handler (Vista20P or VistaSE).
#ifndef LEGACY_SE_PROTOCOL
  std::unique_ptr<Vista20P> vprotocol_;
#else
  std::unique_ptr<VistaSE> vprotocol_;
#endif

  static constexpr const char *TAG = "vista-bus";
  gpio_num_t tx_pin_;          // Primary UART TX gpio.
  gpio_num_t monitor_pin_;     // RX-only gpio for the expansion-bus monitor UART.
  bool invert_rx_{true};       // See set_line_inversion().
  bool invert_monitor_{true};  // See set_line_inversion().
  // Written by rx_tx_task, read by other tasks and the main loop.
  std::atomic<bool> panel_connected_{false};  // Becomes false if no data arrives for 30 s.
  // Set by stop() on the caller's task; the bus tasks exit their loops on it.
  std::atomic<bool> stop_requested_{false};

  // Entry points for xTaskCreate().
  static void rx_tx_task_start(void *args);
  static void monitor_rx_task_start(void *args);

  // Primary task: processes UART events, dispatches received panel frames,
  // and sends queued keypad commands.  Runs at the highest FreeRTOS priority.
  void rx_tx_task_(void *args);

  // Secondary task: reads expansion-bus traffic from the monitor UART and
  // dispatches it for RF / expander decoding.
  void monitor_rx_task_(void *args);

  // Build a type-2 (pulse-only) SendPacket for the given keybus address and
  // push it onto sendQueue.  Used to solicit an F1 response from a device.
  void request_f1_(uint8_t address);

  int64_t last_data_received_ = 0;  // esp_timer timestamp of last received byte.
  int64_t request_f1_time_ = 0;     // Timestamp of last F1 poll request; rate-limits polls.

  // Debug helper (compiled only when ECP_BUS_DEBUG_PULSE is defined): uses the RMT
  // peripheral to capture and log the raw pulse widths on rx_pin.
  void capture_pulse_pattern_(gpio_num_t rx_pin);

  // Configure a UART for the bus; tx_pin == -1 makes it receive-only.
  void init_uart_(uart_port_t u_n, gpio_num_t rx_pin, gpio_num_t tx_pin, bool invert_rx);
};
