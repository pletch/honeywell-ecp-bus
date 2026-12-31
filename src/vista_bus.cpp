// Copyright (C) 2020 Alain Turbide
// Copyright (C) 2025-2026 Tim Pletcher
//
// This file is part of honeywell-ecp-bus, taken from esphome-vistaECP-idf and derived from esphome-vistaECP
// (https://github.com/Dilbert66/esphome-vistaECP).
//
// Licensed under the GNU Lesser General Public License v2.1.
// See COPYING.LESSER in the project root for details.

#include "ecp_bus/vista_bus.h"
#include <cinttypes>
#include "ecp_bus/constants.h"
#include "ecp_bus/expander_map.h"

// Select the matching ECP protocol implementation.
#ifndef LEGACY_SE_PROTOCOL
#include "ecp_bus/ecp_prot_vista20P.h"
#else
#include "ecp_bus/ecp_prot_vistaSE.h"
#endif

// RMT capture is only compiled in when pulse-width debugging is requested.
#ifdef ECP_BUS_DEBUG_PULSE
#include "driver/rmt_rx.h"
#endif

// --- Construction / destruction ---

VistaBus::VistaBus() {
#ifndef LEGACY_SE_PROTOCOL
  vprotocol_ = std::make_unique<Vista20P>(*this);
#else
  vprotocol_ = std::make_unique<VistaSE>(*this);
#endif

  this->receiveQueue = xQueueCreate(K_RECEIVE_QUEUE_DEPTH, sizeof(ReceivedPacket));    // app reads decoded frames here
  this->sendQueue = xQueueCreate(K_SEND_QUEUE_DEPTH, sizeof(SendPacket));              // app posts commands here
  this->deviceMsgQueue = xQueueCreate(K_DEVICE_MSG_QUEUE_DEPTH, sizeof(DeviceMsg));    // expander/RF notifications
  this->rf_direct_queue = xQueueCreate(K_RF_DIRECT_QUEUE_DEPTH, sizeof(RfDirectMsg));  // fast direct-to-HA RF path

  this->rx_tx_task_Handle = nullptr;
  this->monitor_rx_task_Handle = nullptr;
  this->uartevtQueue = nullptr;
  this->panel_connected_ = false;
  this->stop_requested_ = false;
  this->LRRemulation = false;
  this->EXPemulation = false;
  this->RFRemulation = false;
}

VistaBus::~VistaBus() {
  // If the UART task is still running, request a clean shutdown first so
  // the UART driver is not deleted while the task is using it.
  if (this->rx_tx_task_Handle != nullptr)
    stop();

  vQueueDelete(this->receiveQueue);
  vQueueDelete(this->sendQueue);
  vQueueDelete(this->deviceMsgQueue);
  if (this->rf_direct_queue != nullptr)
    vQueueDelete(this->rf_direct_queue);
}

// --- begin() / stop() ---

void VistaBus::begin(int uartnum, int rxpin, int txpin, int extuartnum, int monitorpin) {
  this->uart_num = static_cast<uart_port_t>(uartnum);
  this->rx_pin = static_cast<gpio_num_t>(rxpin);
  this->tx_pin_ = static_cast<gpio_num_t>(txpin);
  this->ext_uart_num = static_cast<uart_port_t>(extuartnum);
  this->monitor_pin_ = static_cast<gpio_num_t>(monitorpin);

  // Abort early if queue memory was not allocated (e.g. heap exhaustion).
  if (this->receiveQueue == nullptr || this->sendQueue == nullptr || this->deviceMsgQueue == nullptr ||
      this->rf_direct_queue == nullptr) {
    ECP_LOGE(TAG, "Memory for task queues was not allocated. Aborting!");
    return;
  }

  // Initialize the primary UART for bidirectional ECP keypad traffic.
  init_uart_(this->uart_num, this->rx_pin, this->tx_pin_, this->invert_rx_);

  // Highest priority, to answer the panel's polls in time.  Not pinned on purpose: the UART interrupt runs on the
  // caller's core, and pinning this task to the other core made frame corruption much worse.
  // Resolve the UART clock now, while nothing is time-critical, so that baud switches are quick.
  cache_baud_clock();

  xTaskCreate(rx_tx_task_start, "uart_rx_tx_task", K_UART_RX_TX_TASK_STACK_SIZE, (void *) this,
              configMAX_PRIORITIES - 1, &this->rx_tx_task_Handle);

  // Optional monitor UART on the green wire, for what other devices send.  Lower priority: it only receives.
  if (this->monitor_pin_ != -1) {
    // tx_pin == -1 tells init_uart to install in RX-only mode.
    init_uart_(this->ext_uart_num, this->monitor_pin_, static_cast<gpio_num_t>(-1), this->invert_monitor_);
    xTaskCreate(monitor_rx_task_start, "uart_monitor_rx_task", K_UART_MONITOR_TASK_STACK_SIZE, (void *) this,
                configMAX_PRIORITIES - 10, &this->monitor_rx_task_Handle);
  }
}

bool VistaBus::stop() {
  this->stop_requested_ = true;

  // Wake monitor_rx_task so it sees stop_requested_.  It waits on a task notification or on a read of ext_uart_num;
  // the notification ends the first, and a byte sent on green, which it hears, ends the second.
  char tmp[1] = {static_cast<char>(0xFF)};
  while (monitor_rx_task_Handle != nullptr) {
    TaskHandle_t mon = monitor_rx_task_Handle;
    if (mon != nullptr)
      xTaskNotify(mon, 0, eSetValueWithOverwrite);
    uart_write_bytes(this->uart_num, tmp, 1);
    vTaskDelay(pdMS_TO_TICKS(500));
  }

  // Wait for the primary task to exit its loop and clear its handle.
  while (rx_tx_task_Handle != nullptr)
    vTaskDelay(pdMS_TO_TICKS(20));

  uart_driver_delete(this->uart_num);
  if (this->monitor_pin_ != -1)
    uart_driver_delete(this->ext_uart_num);

  // Post a sentinel packet (type == -1) so any caller blocked in
  // read_packet(with_delay=true) unblocks and can detect the shutdown.
  ReceivedPacket sentinel{};
  sentinel.type = -1;
  xQueueSend(this->receiveQueue, &sentinel, pdMS_TO_TICKS(100));

  return true;
}

// --- Application-facing write helpers ---

// Queue a keypad command for the rx_tx_task to transmit.
// type == 1 → the protocol layer will encode the payload before sending.
bool VistaBus::write(const char *data_to_write, int size, int keypadaddress, int sequence) {
  SendPacket sendpkt;
  if (size > 24)
    size = 24;
  memcpy(sendpkt.payload, data_to_write, static_cast<size_t>(size));
  sendpkt.keypadaddress = keypadaddress;
  sendpkt.type = 1;
  sendpkt.size = size;
  sendpkt.sequence = static_cast<char>(sequence);
  return xQueueSend(sendQueue, &sendpkt, 0) == pdPASS;
}

// Queue a pre-encoded (hex) payload for direct transmission.
// type == 0 → bypasses the protocol encoding step.
bool VistaBus::writedirect(const char *hex_data_to_write, int size, int keypadaddress, int sequence) {
  SendPacket sendpkt;
  if (size > 24)
    return false;
  memcpy(sendpkt.payload, hex_data_to_write, static_cast<size_t>(size));
  sendpkt.keypadaddress = keypadaddress;
  sendpkt.type = 0;
  sendpkt.size = size;
  sendpkt.sequence = static_cast<char>(sequence);
  return xQueueSend(sendQueue, &sendpkt, 0) == pdPASS;
}

void VistaBus::wake_receiver() {
  ReceivedPacket sentinel{};
  sentinel.type = -1;
  // A full queue needs no sentinel: the receiver has packets to wake for.
  xQueueSend(this->receiveQueue, &sentinel, 0);
}

bool VistaBus::send_pending() const {
  return uxQueueMessagesWaiting(sendQueue) > 0 ||
         (vprotocol_ != nullptr && (vprotocol_->req_to_send || vprotocol_->burst_pending()));
}

bool VistaBus::connected() const { return this->panel_connected_; }

void VistaBus::emulate_lrr(bool enabled) { LRRemulation = enabled; }

// --- ECP_BUS_DEBUG_PULSE helper — captures raw keybus pulse timings via the RMT peripheral ---

#ifdef ECP_BUS_DEBUG_PULSE
// ISR callback: fires when the RMT receiver has finished capturing a symbol
// sequence.  Posts the event data to receive_queue so the task can log it.
static bool rmt_rx_done_callback(rmt_channel_handle_t channel, const rmt_rx_done_event_data_t *edata, void *user_data) {
  BaseType_t high_task_wakeup = pdFALSE;
  QueueHandle_t receive_queue = (QueueHandle_t) user_data;
  xQueueSendFromISR(receive_queue, edata, &high_task_wakeup);
  return high_task_wakeup == pdTRUE;
}

// Capture one burst on rx_pin and log the low and high durations in microseconds.
void VistaBus::capture_pulse_pattern_(gpio_num_t rx_pin) {
  rmt_channel_handle_t rx_chan = nullptr;
  rmt_rx_channel_config_t rx_chan_config = {.gpio_num = rx_pin,
                                            .clk_src = RMT_CLK_SRC_DEFAULT,
                                            .resolution_hz = 1 * 1000 * 1000,
                                            .mem_block_symbols = 64,
                                            .intr_priority = 0,
                                            .flags = {
                                                .invert_in = this->invert_rx_,
                                                .with_dma = false,
                                            }};
  ESP_ERROR_CHECK(rmt_new_rx_channel(&rx_chan_config, &rx_chan));

  QueueHandle_t receive_queue = xQueueCreate(1, sizeof(rmt_rx_done_event_data_t));
  ESP_ERROR_CHECK(rmt_enable(rx_chan));

  rmt_rx_event_callbacks_t cbs = {.on_recv_done = rmt_rx_done_callback};
  ESP_ERROR_CHECK(rmt_rx_register_event_callbacks(rx_chan, &cbs, receive_queue));

  rmt_receive_config_t receive_config = {.signal_range_min_ns = 2000,      // ignore glitches < 2 µs
                                         .signal_range_max_ns = 20000000,  // end-of-packet idle > 20 ms
                                         .flags = {.en_partial_rx = false}};

  rmt_symbol_word_t raw_symbols[64];
  ESP_ERROR_CHECK(rmt_receive(rx_chan, raw_symbols, sizeof(raw_symbols), &receive_config));

  rmt_rx_done_event_data_t rx_data;
  xQueueReceive(receive_queue, &rx_data, portMAX_DELAY);
  ECP_LOGI(TAG, "Received %d symbols", rx_data.num_symbols);
  for (int i = 0; i < rx_data.num_symbols; i++) {
    ECP_LOGI(TAG, "Low(us): %05d  High(us): %05d", rx_data.received_symbols[i].duration0,
             rx_data.received_symbols[i].duration1);
  }

  ESP_ERROR_CHECK(rmt_disable(rx_chan));
  ESP_ERROR_CHECK(rmt_del_channel(rx_chan));
  vQueueDelete(receive_queue);
}
#endif

// --- read_packet — application-facing receive ---

bool VistaBus::read_packet(char *data, int &len, int &type, int &src, bool with_delay) {
  ReceivedPacket pkt{};
  const bool result = with_delay ? xQueueReceive(this->receiveQueue, &pkt, portMAX_DELAY) == pdPASS
                                 : xQueueReceive(this->receiveQueue, &pkt, 0) == pdPASS;

  if (result) {
    // Clamp: a bad size would write past the caller's buffer, which is at least as large as the payload.
    int n = pkt.size;
    if (n < 0)
      n = 0;
    if (n > static_cast<int>(sizeof(pkt.payload)))
      n = static_cast<int>(sizeof(pkt.payload));

    memcpy(data, pkt.payload, static_cast<size_t>(n));
    len = n;
    type = pkt.type;
    src = pkt.source;
    return true;
  }
  return false;
}

// --- init_uart — hardware UART configuration for ECP-bus operation ---

// ECP runs at 4800 baud 8E2.  TX is always inverted, which keeps the line driver off while the UART idles; RX depends
// on the interface (invert_rx).  tx_pin == -1 makes the port receive-only.
void VistaBus::init_uart_(uart_port_t u_n, gpio_num_t rx_pin, gpio_num_t tx_pin, bool invert_rx) {
  const uart_config_t uart_config = {.baud_rate = static_cast<int>(K_ECP_BAUD_STANDARD),
                                     .data_bits = UART_DATA_8_BITS,
                                     .parity = UART_PARITY_EVEN,
                                     .stop_bits = UART_STOP_BITS_2,
                                     .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                                     .rx_flow_ctrl_thresh = 0,
                                     .source_clk = UART_SCLK_DEFAULT,
                                     .flags = {}};

  // Keep the UART ISR running while an SPI flash write disables the cache; without this an NVS commit masks it for
  // tens of ms and a frame in progress is cut short.  Needs CONFIG_UART_ISR_IN_IRAM, which __init__.py sets.
  const int intr_alloc_flags = ESP_INTR_FLAG_IRAM;

  // The receive-only port has no TX buffer and no event queue.
  if (static_cast<int>(tx_pin) == -1) {
    ESP_ERROR_CHECK(uart_driver_install(u_n, K_RX_BUF_SIZE + 8, 0, 0, nullptr, intr_alloc_flags));
  } else {
    ESP_ERROR_CHECK(
        uart_driver_install(u_n, K_RX_BUF_SIZE + 8, 0, K_UART_EVENT_QUEUE_DEPTH, &uartevtQueue, intr_alloc_flags));
  }

  ESP_ERROR_CHECK(uart_param_config(u_n, &uart_config));
  ESP_ERROR_CHECK(uart_set_pin(u_n, tx_pin, rx_pin, -1, -1));

  // Trigger a UART_DATA event after 2 symbol-times of silence — this provides
  // the inter-byte gap detection used to delimit ECP frames.
  ESP_ERROR_CHECK(uart_set_rx_timeout(u_n, 2));

  ESP_ERROR_CHECK(uart_set_tx_empty_threshold(u_n, 1));
  ESP_ERROR_CHECK(uart_enable_rx_intr(u_n));

  if (static_cast<int>(tx_pin) == -1) {
    // Monitor-only port: single-byte RX threshold, RX inversion as configured.
    ESP_ERROR_CHECK(uart_set_rx_full_threshold(u_n, 1));
    ESP_ERROR_CHECK(uart_set_line_inverse(u_n, invert_rx ? UART_SIGNAL_RXD_INV : UART_SIGNAL_INV_DISABLE));
  } else {
    // Full-duplex port: TX always inverted, RX inversion as configured.
    ESP_ERROR_CHECK(uart_set_rx_full_threshold(u_n, 1));
    ESP_ERROR_CHECK(
        uart_set_line_inverse(u_n, UART_SIGNAL_TXD_INV | (invert_rx ? UART_SIGNAL_RXD_INV : UART_SIGNAL_INV_DISABLE)));
    ESP_ERROR_CHECK(uart_enable_tx_intr(u_n, 1, 0));
  }
}

// Look up the UART source clock once, so that set_baud_fast() need not: that lookup is the slow part of
// uart_set_baudrate().  Both rates are first tried through the driver, which proves them and leaves the port at 4800.
//
// The value holds only while the source clock does not change.  CONFIG_PM_ENABLE is off, so it is safe; with
// frequency scaling, call this again after every clock change.
void VistaBus::cache_baud_clock() {
  if (uart_set_baudrate(this->uart_num, K_ECP_BAUD_LEGACY) != ESP_OK) {
    ECP_LOGW(TAG, "could not set %u baud; fast rate switching disabled", static_cast<unsigned>(K_ECP_BAUD_LEGACY));
    uart_set_baudrate(this->uart_num, K_ECP_BAUD_STANDARD);
    return;
  }
  if (uart_set_baudrate(this->uart_num, K_ECP_BAUD_STANDARD) != ESP_OK) {
    ECP_LOGW(TAG, "could not restore %u baud; fast rate switching disabled",
             static_cast<unsigned>(K_ECP_BAUD_STANDARD));
    return;
  }

  uint32_t sclk_freq = 0;
  if (esp_clk_tree_src_get_freq_hz(static_cast<soc_module_clk_t>(UART_SCLK_DEFAULT),
                                   ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &sclk_freq) != ESP_OK ||
      sclk_freq == 0) {
    ECP_LOGW(TAG, "could not resolve UART source clock; fast rate switching disabled");
    return;
  }

  this->baud_sclk_freq = sclk_freq;
  this->baud_fast_valid = true;
  ECP_LOGD(TAG, "ECP baud switching armed: sclk=%lu Hz", static_cast<unsigned long>(sclk_freq));
}

// See the declaration in vista_bus.h.
void VistaBus::set_baud_fast(uart_port_t port, bool standard) {
  if (!baud_fast_valid) {
    // Clock never resolved.  Correctness first: fall back to the driver.
    uart_set_baudrate(port, standard ? K_ECP_BAUD_STANDARD : K_ECP_BAUD_LEGACY);
    return;
  }

  const uint32_t baud = standard ? K_ECP_BAUD_STANDARD : K_ECP_BAUD_LEGACY;

  portENTER_CRITICAL(&baud_mux);
  // Where several peripherals share one clock controller (only the ESP32-P4 as of IDF 6.1) the write must hold the
  // RCC lock.  Nothing else takes baud_mux, so nesting is safe.
#if SOC_PERIPH_CLK_CTRL_SHARED
  PERIPH_RCC_ATOMIC() { uart_ll_set_baudrate(UART_LL_GET_HW(port), baud, baud_sclk_freq); }
#else
  uart_ll_set_baudrate(UART_LL_GET_HW(port), baud, baud_sclk_freq);
#endif
  portEXIT_CRITICAL(&baud_mux);
}

// --- rx_tx_task — primary FreeRTOS task ---

// The bus driver.  Each pass:
//   1. nudges the panel to poll a device that has a message waiting (deviceMsgQueue)
//   2. exits if a stop was requested and the monitor task is gone
//   3. marks the panel disconnected after 30 s of silence
//   4. loads the next packet to send, waits for one UART event and hands any header byte to its dispatcher
void VistaBus::rx_tx_task_(void *args) {
  // Configure the RX GPIO for any-edge interrupts.  The protocol layer uses
  // this to detect the start-of-frame pulse that precedes each panel packet.
  gpio_config_t io_conf = {
      .pin_bit_mask = static_cast<uint64_t>(1ULL << this->rx_pin),
      .mode = GPIO_MODE_INPUT,
      .pull_up_en = GPIO_PULLUP_ENABLE,
      .pull_down_en = GPIO_PULLDOWN_DISABLE,
      .intr_type = GPIO_INTR_ANYEDGE,
  };

  gpio_config(&io_conf);
  (void) gpio_install_isr_service(0);  // no-op if already installed

  SendPacket pkt_to_send;
  while (true) {
    // A device message is waiting and no send is in progress: ask the panel to poll that device, at most once per
    // K_PULSE_CYCLE_PERIOD.
    if (uxQueueMessagesWaiting(deviceMsgQueue) && !vprotocol_->req_to_send &&
        (esp_timer_get_time() - request_f1_time_ > K_PULSE_CYCLE_PERIOD * 1000)) {
      DeviceMsg q_msg;
      xQueuePeek(deviceMsgQueue, &q_msg, pdMS_TO_TICKS(0));
      if (esp_timer_get_time() - q_msg.time < K_DEVICE_MSG_MAX_WAIT_US) {
        request_f1_(q_msg.address);
        request_f1_time_ = esp_timer_get_time();
      } else {
        // Message has waited K_DEVICE_MSG_MAX_WAIT_US with no F1 window — drop it.
        xQueueReceive(deviceMsgQueue, &q_msg, pdMS_TO_TICKS(0));
        ECP_LOGE(TAG,
                 "Dropping msg for device at address %d — no F1 window in %llu s. "
                 "The panel now holds a stale state for this device until it "
                 "next reports.",
                 q_msg.address, static_cast<unsigned long long>(K_DEVICE_MSG_MAX_WAIT_US / 1000000));
      }
    }

    // Only once the monitor task has gone: stop() still needs this UART to wake it.
    if (this->stop_requested_ && monitor_rx_task_Handle == nullptr) {
      this->panel_connected_ = false;
      break;
    }

    // An active panel sends several frames a second.
    const int64_t now = esp_timer_get_time();
    if (now - last_data_received_ > 30LL * 1000 * 1000)
      this->panel_connected_ = false;

#ifdef ECP_BUS_DEBUG_PULSE
    // Capture a single burst of RMT pulse data after 60 s of operation
    // to allow the bus to stabilize before sampling.
    if (now > 60LL * 1000 * 1000) {
      ECP_LOGE(TAG, "Collecting pulse pattern at %lld", now);
      capture_pulse_pattern_(this->rx_pin);
      vTaskDelay(10);
      continue;
    }
#endif

    vprotocol_->check_send_q(pkt_to_send);

    // Handles one UART event, sends pkt_to_send if the panel gives us the window, and returns the number of bytes
    // received (0 or 1).
    uint8_t buf[1];
    const int rx_bytes = vprotocol_->handle_uart_events(pkt_to_send, buf);

    if (!rx_bytes)
      vprotocol_->flush_unrecognized(false);

    if (rx_bytes) {
      this->panel_connected_ = true;
      last_data_received_ = esp_timer_get_time();

      // A type-2 send is only the address mark: once marked, it is done.
      if (vprotocol_->req_to_send && vprotocol_->pulse_marked && pkt_to_send.type == 2)
        vprotocol_->req_to_send = false;

      // Keep a run of unrecognized bytes ahead of the frame that ends it.
      switch (buf[0]) {
        case 0xF2:
        case 0xF6:
        case 0xF7:
        case 0xF8:
        case 0xF9:
        case 0xFA:
        case 0xFB:
        case 0xFE:
          vprotocol_->flush_unrecognized(true);
          break;
        default:
          break;
      }

      if (buf[0] == 0xF2) {
        vprotocol_->dispatch_f2();  // keypad poll
      } else if (buf[0] == 0xF6) {
        vprotocol_->dispatch_f6(pkt_to_send);  // status / command packet
      } else if (buf[0] == 0xF7) {
        vprotocol_->dispatch_f7();  // long-range radio message
      } else if (buf[0] == 0xF8) {
        vprotocol_->dispatch_f8();  // zone-expander poll
      } else if (buf[0] == 0xF9) {
        vprotocol_->dispatch_f9();  // RF receiver poll
      } else if (buf[0] == 0xFA && vprotocol_->is_2400) {
        vprotocol_->dispatch_fa();  // 2400-series extended status
      } else if (buf[0] == 0xFB && vprotocol_->is_2400) {
        vprotocol_->dispatch_fb();  // 2400-series extended data
      } else if (vprotocol_->legacy_protocol && vprotocol_->is_2400) {
        vprotocol_->dispatch_legacy_status_packet(buf[0]);  // SE-series status
      } else if (buf[0] == 0xFE && !vprotocol_->legacy_protocol) {
        vprotocol_->dispatch_fe();  // zone programming
      } else {
        // Zeros between frames are discarded there.
        vprotocol_->note_unrecognized_byte(buf[0]);
      }
    }

    // Track consecutive failed send attempts and log / back-off as needed.
    vprotocol_->track_write_attempts();
  }

  ECP_LOGI(TAG, "Stopping rx_tx_task");
  this->rx_tx_task_Handle = nullptr;
  vTaskDelete(nullptr);  // FreeRTOS requires a task to delete itself this way
}

// --- monitor_rx_task — secondary (expansion-bus) receive task ---

// Reads what other devices send on the green wire: keypads, touchscreens, expanders, RF receivers and the LRR.
//
// 'val' is not made of received bytes.  It is the context word rx_tx_task sends when it sees a poll on yellow (header,
// address and, for some, type, one byte each), and it picks the handler.  buf[0] is the first green byte; the handler
// reads the rest of the reply itself.
void VistaBus::monitor_rx_task_(void *args) {
  uint8_t buf[1];
  uint32_t val = 0;  // context word of the poll being answered

  while (true) {
    if (this->stop_requested_)
      break;

    // monitor_task_sync blocks until a byte is available on the extension
    // UART, then returns it in buf[0] and accumulates it into val.
    const int rx_bytes = vprotocol_->monitor_task_sync(buf, val);
    if (rx_bytes) {
      if (static_cast<uint8_t>(val >> 8) == 0xF6) {
        vprotocol_->dispatch_ext_f6(val, buf[0]);  // keypad or AUI reply
        val = 0;
      } else if (static_cast<uint8_t>(val >> 8) == 0xF8) {
        vprotocol_->dispatch_ext_f8(val, buf[0]);  // RIS or phone module reply
        val = 0;
      } else if (static_cast<uint8_t>(val >> 16) == 0xF9) {
        vprotocol_->dispatch_ext_f9(val, buf[0]);  // LRR reply
        val = 0;
      } else if (static_cast<uint8_t>(val >> 16) == 0xFA) {
        vprotocol_->dispatch_ext_fa(val, buf[0], vprotocol_->legacy_protocol);
        val = 0;
      } else if (static_cast<uint8_t>(val >> 16) == 0xFB) {
        vprotocol_->dispatch_ext_fb(val, buf[0]);
        val = 0;
      } else {
#ifdef ECP_BUS_DEBUG_LOG
        vprotocol_->dispatch_debug(buf[0], 1);
#endif
      }
    }
  }

  ECP_LOGI(TAG, "Stopping monitor_rx_task");
  this->monitor_rx_task_Handle = nullptr;
  vTaskDelete(nullptr);
}

// --- Zone-expander helpers ---

// Bit of a zone in its expander's status and supervision bytes.  On SE the one expander has zone 10 at bit 7 and zone
// 17 at bit 0; for the 20P see expander_zone_bit().
static uint8_t get_zone_bit(uint8_t zone, bool legacy_protocol) {
  if (legacy_protocol) {
    const uint8_t offset = static_cast<uint8_t>((zone - 10) & 0x07);
    return static_cast<uint8_t>(1u << (7 - offset));
  }
  return esphome::alarm_panel::expander_zone_bit(zone);
}

// Expander address for a zone, or 0 if no emulated expander can carry it.  0 is the RF receiver's default address, so
// it must never be used for an expander.
static uint8_t expander_address_for(uint8_t zone, bool legacy_protocol) {
  if (legacy_protocol)
    return (zone >= 10 && zone <= 17) ? 1 : 0;
  return esphome::alarm_panel::expander_address_for_zone(zone);
}

VistaBus::EmulatedExpander *VistaBus::get_expander(uint8_t address) {
  for (auto &it : emulated_expanders) {
    if (it.address == address)
      return &it;
  }
  return nullptr;
}

// Queue an address mark (type 2) that asks the panel to poll the device at 'address'.
void VistaBus::request_f1_(uint8_t address) {
  SendPacket pkt{};
  pkt.type = 2;
  pkt.keypadaddress = address;
  pkt.payload[0] = 0;
  pkt.size = 0;
  pkt.sequence = 0;  // type-2 pulse carries no sequence; set it explicitly

  // To the front: this is the first step in relaying a zone state the panel cannot learn any other way, and the
  // message expires after K_DEVICE_MSG_MAX_WAIT_US.  An optional AUI query ahead of it holds the slot for 1.7 to 2.6
  // s.  The messages themselves stay in order in deviceMsgQueue.
  xQueueSendToFront(sendQueue, &pkt, 0);
}

// Update the open/closed status bit for a zone on its expander and enqueue a
// DeviceMsg so the rx_tx_task will request an F1 poll slot.
void VistaBus::set_zone_status_bit(uint8_t zone, bool open) {
  const uint8_t address = expander_address_for(zone, vprotocol_->legacy_protocol);
  if (address == 0)
    return;  // not an expander zone; add_emulated_expander already warned

  EmulatedExpander *expander = get_expander(address);
  if (expander != nullptr) {
    const uint8_t bit = get_zone_bit(zone, vprotocol_->legacy_protocol);

    // Set or clear the status bit while leaving all other zone bits unchanged.
    expander->zone_status_bits = static_cast<char>(open ? (static_cast<uint8_t>(expander->zone_status_bits) | bit)
                                                        : (static_cast<uint8_t>(expander->zone_status_bits) & ~bit));

    // Notify the rx_tx_task that this expander needs an F1 poll.
    DeviceMsg exp_msg;
    exp_msg.address = address;
    exp_msg.source = zone;
    exp_msg.msg = static_cast<uint8_t>(open);
    exp_msg.time = esp_timer_get_time();

    // Less serious than losing an RF message: zone_status_bits is already updated, and the reply to the panel's F7
    // poll carries it.
    if (xQueueSend(deviceMsgQueue, &exp_msg, 0) != pdPASS)
      ECP_LOGW(TAG, "Device message queue full; dropped expander notify for zone %d.", zone);
  }
}

void VistaBus::send_rf_msg(uint32_t serial, uint8_t msg) {
  DeviceMsg rf_msg;
  rf_msg.address = emulated_rf_receiver.address;
  rf_msg.source = serial;
  rf_msg.msg = msg;
  rf_msg.time = esp_timer_get_time();

  // A full queue loses the message with no other trace, and an RF state is not
  // something that gets re-sent until the sensor next transmits.  Say so.
  if (xQueueSend(deviceMsgQueue, &rf_msg, 0) != pdPASS)
    ECP_LOGE(TAG, "Device message queue full; dropped RF state for serial %" PRIu32 " (msg 0x%02X).", serial, msg);
}

// A new expander is added if none has this zone's address yet.  Clearing the supervision bit marks the zone as
// enrolled.
void VistaBus::add_emulated_expander(uint8_t zone) {
  const uint8_t address = expander_address_for(zone, vprotocol_->legacy_protocol);
  if (address == 0) {
    ECP_LOGE(TAG, "Zone %d cannot be an emulated expander zone (%s); not emulating it.", zone,
             vprotocol_->legacy_protocol ? "SE expander carries zones 10-17" : "expanders carry zones 9-48");
    return;
  }

  const uint8_t bit = get_zone_bit(zone, vprotocol_->legacy_protocol);

  EmulatedExpander *expander = get_expander(address);
  if (expander == nullptr) {
    // First zone for this expander address — create the expander entry.
    EmulatedExpander new_expander;
    new_expander.address = address;
    new_expander.supervision_bits = static_cast<char>(static_cast<uint8_t>(new_expander.supervision_bits) & ~bit);
    this->emulated_expanders.push_back(new_expander);
    ECP_LOGI(TAG, "Adding emulated expander address:%d for zone:%d", address, zone);
    EXPemulation = true;
  } else {
    // Expander already exists — just enroll this additional zone.
    expander->supervision_bits = static_cast<char>(static_cast<uint8_t>(expander->supervision_bits) & ~bit);
    ECP_LOGI(TAG, "Existing emulated expander address:%d handling zone:%d", address, zone);
  }
}

// Enable RF receiver emulation at the specified keybus address.
void VistaBus::emulate_rfr(uint8_t address) {
  RFRemulation = true;
  emulated_rf_receiver.address = address;
}

// --- Static trampolines — required by xTaskCreate which takes a plain function pointer ---

void VistaBus::rx_tx_task_start(void *args) {
  VistaBus *tsk = static_cast<VistaBus *>(args);
  tsk->rx_tx_task_(args);
}

void VistaBus::monitor_rx_task_start(void *args) {
  VistaBus *tsk = static_cast<VistaBus *>(args);
  tsk->monitor_rx_task_(args);
}
