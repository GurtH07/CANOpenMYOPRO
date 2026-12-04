/**
 * @file canopen_example.cpp
 * @brief Interactive CANopen (CiA 301 / CiA 402) controller for Maxon EPOS4 Compact 50/5 CAN
 *        using ESP32 and ESP-IDF v6.1 native TWAI (esp_twai.h).
 *
 * Project Origin & Credits:
 * - Project scaffolding & `espp::CanopenClient` / `espp::Ds402Drive` libraries from the
 *   ESP++ (`espp`) CANopen component example (esp-cpp/espp).
 * - Hardware driver (`esp_twai.h`), mechanical scaling, and interactive serial CLI generated
 *   with AI assistance (Google Gemini) for ESP-IDF v6.1 + Adafruit CAN Pal (TJA1051T/3).
 *
 * Hardware Connections:
 * - ESP32 3V3       -> Adafruit CAN Pal Vcc
 * - ESP32 GND       -> Adafruit CAN Pal GND & EPOS4 X11 Pin 3 (GND)
 * - ESP32 D25 (25)  -> Adafruit CAN Pal TX
 * - ESP32 D26 (26)  -> Adafruit CAN Pal RX
 * - CAN Pal H       -> EPOS4 X11 Pin 1 (CAN high)
 * - CAN Pal L       -> EPOS4 X11 Pin 2 (CAN low)
 * - Termination     -> CAN Pal switch ON + EPOS4 SW1 Switch 7 ON (~60 ohms across H & L)
 * - EPOS4 SW1 DIP   -> Switch 1 ON (Node-ID = 1), Switch 6 OFF (250 kbit/s), Switch 7 ON (120 ohm)
 */

#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

#include "canopen_client.hpp"
#include "driver/uart.h"
#include "ds402.hpp"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "logger.hpp"

using namespace std::chrono_literals;

// --- MECHANICAL RATIOS (Calibrated for Maxon Motor + Gearhead + Belt Drive) ---
static constexpr double GEARBOX_RATIO = 15.625;     // Maxon planetary gearhead ratio (125/8 = 15.625:1)
static constexpr double MOTOR_PULLEY_TEETH = 36.0;  // Motor output pulley tooth count
static constexpr double SHAFT_PULLEY_TEETH = 36.0;  // Driven shaft pulley tooth count (update when belt is installed)

// --- CAN / HARDWARE PINS ---
static constexpr gpio_num_t CAN_TX_PIN = GPIO_NUM_25;
static constexpr gpio_num_t CAN_RX_PIN = GPIO_NUM_26;
static constexpr uint32_t CAN_BITRATE = 250000;     // Must match EPOS4 object 0x2001 (3 = 250 kbit/s)
static constexpr uint8_t EPOS4_NODE_ID = 1;         // Must match EPOS4 SW1 DIP switches (Switch 1 ON = 1)

static std::string read_serial_line() {
  std::string line;
  while (true) {
    int c = std::getchar();
    if (c == EOF) {
      std::this_thread::sleep_for(20ms);
      continue;
    }
    if (c == '\n' || c == '\r') {
      if (!line.empty()) {
        std::printf("\n");
        return line;
      }
    } else if (c == '\b' || c == 127) {
      if (!line.empty()) {
        line.pop_back();
        std::printf("\b \b");
      }
    } else {
      line.push_back(static_cast<char>(c));
      std::putchar(c);
    }
  }
}

extern "C" void app_main(void) {
  static espp::Logger logger({.tag = "EPOS4 Control", .level = espp::Logger::Verbosity::INFO});
  static espp::CanopenClient *client_ptr = nullptr;
  static twai_node_handle_t node_hdl = nullptr;
  static QueueHandle_t rx_queue = xQueueCreate(32, sizeof(espp::CanopenClient::CanFrame));

  // Initialize ESP-IDF v6.1 native TWAI peripheral
  twai_onchip_node_config_t node_config = {};
  node_config.io_cfg.tx = CAN_TX_PIN;
  node_config.io_cfg.rx = CAN_RX_PIN;
  node_config.io_cfg.quanta_clk_out = GPIO_NUM_NC;
  node_config.io_cfg.bus_off_indicator = GPIO_NUM_NC;
  node_config.bit_timing.bitrate = CAN_BITRATE;
  node_config.tx_queue_depth = 5;

  ESP_ERROR_CHECK(twai_new_node_onchip(&node_config, &node_hdl));

  // ISR-safe receive callback pushes incoming CAN frames to a FreeRTOS queue
  twai_event_callbacks_t cbs = {};
  cbs.on_rx_done = [](twai_node_handle_t handle, const twai_rx_done_event_data_t *edata,
                      void *user_ctx) -> bool {
    std::array<uint8_t, 8> rx_buf{};
    twai_frame_t rx_frame = {};
    rx_frame.buffer = rx_buf.data();
    rx_frame.buffer_len = rx_buf.size();

    BaseType_t higher_prio_woken = pdFALSE;
    if (twai_node_receive_from_isr(handle, &rx_frame) == ESP_OK) {
      espp::CanopenClient::CanFrame cf{};
      cf.id = rx_frame.header.id;
      cf.extended = rx_frame.header.ide != 0;
      cf.rtr = rx_frame.header.rtr != 0;
      cf.dlc = rx_frame.header.dlc;
      for (uint8_t i = 0; i < cf.dlc && i < 8; ++i) {
        cf.data[i] = rx_buf[i];
      }
      xQueueSendFromISR(rx_queue, &cf, &higher_prio_woken);
    }
    return higher_prio_woken == pdTRUE;
  };
  twai_node_register_event_callbacks(node_hdl, &cbs, nullptr);
  ESP_ERROR_CHECK(twai_node_enable(node_hdl));

  // Configure CANopen client transport over TWAI
  static espp::CanopenClient client({
      .node_id = EPOS4_NODE_ID,
      .send =
          [](const espp::CanopenClient::CanFrame &frame) {
            static std::array<uint8_t, 8> tx_buf{};
            tx_buf.fill(0);
            for (uint8_t i = 0; i < frame.dlc && i < 8; ++i) {
              tx_buf[i] = frame.data[i];
            }
            twai_frame_t tx_msg{};
            tx_msg.header.id = frame.id & 0x7FF;
            tx_msg.header.ide = 0;
            tx_msg.header.rtr = 0;
            tx_msg.header.fdf = 0;
            tx_msg.buffer = tx_buf.data();
            tx_msg.buffer_len = frame.dlc;

            if (twai_node_transmit(node_hdl, &tx_msg, 200) != ESP_OK) return false;
            return twai_node_transmit_wait_all_done(node_hdl, 200) == ESP_OK;
          },
      .sdo_timeout = 500ms,
      .log_level = espp::Logger::Verbosity::WARN,
  });
  client_ptr = &client;

  // Worker thread to process queued CAN frames outside the ISR
  std::thread rx_worker([]() {
    espp::CanopenClient::CanFrame cf{};
    while (true) {
      if (xQueueReceive(rx_queue, &cf, portMAX_DELAY) == pdTRUE && client_ptr) {
        client_ptr->process_frame(cf);
      }
    }
  });
  rx_worker.detach();

  // Put EPOS4 into CANopen Operational state
  std::error_code ec;
  while (!client.nmt_start(ec)) {
    logger.warn("Waiting for EPOS4...");
    std::this_thread::sleep_for(500ms);
  }

  // Read encoder pulses per revolution from EPOS4 (0x3010:01) and calculate quadrature counts/deg
  uint32_t encoder_pulses = client.read_u32(0x3010, 0x01, ec);
  if (ec || encoder_pulses == 0) {
    encoder_pulses = 1024;
    logger.warn("Could not read 0x3010:01, defaulting to {} pulses/rev", encoder_pulses);
  }
  const double quad_counts_per_motor_rev = static_cast<double>(encoder_pulses) * 4.0;
  const double belt_ratio = SHAFT_PULLEY_TEETH / MOTOR_PULLEY_TEETH;
  const double counts_per_output_deg =
      (quad_counts_per_motor_rev * GEARBOX_RATIO * belt_ratio) / 360.0;

  logger.info("Connected to EPOS4! Encoder: {} pulses/rev ({} quad counts/rev)",
              encoder_pulses, static_cast<int>(quad_counts_per_motor_rev));
  logger.info("Scale: {:.2f} encoder counts per output degree", counts_per_output_deg);

  espp::Ds402Drive drive(client, {.state_timeout = 1s, .poll_period = 20ms});

  // Reset faults if needed and set motion profile defaults
  if (drive.get_state(ec) == espp::Ds402Drive::State::Fault) {
    drive.fault_reset(ec);
  }
  client.write_u32(0x6081, 0x00, 1500, ec);  // Profile velocity for angle moves (1500 rpm)
  client.write_u32(0x6083, 0x00, 10000, ec); // Profile acceleration (10000 rpm/s)
  client.write_u32(0x6084, 0x00, 10000, ec); // Profile deceleration (10000 rpm/s)
  drive.enable_operation(ec);

  std::printf("\n============================================\n");
  std::printf(" EPOS4 Interactive Serial Control Ready!\n");
  std::printf(" Commands:\n");
  std::printf("   v <rpm>   -> Spin at velocity (e.g. 'v 1500' or 'v -1000')\n");
  std::printf("   a <deg>   -> Move relative angle (e.g. 'a 90' or 'a -180')\n");
  std::printf("   p <deg>   -> Move to absolute angle (e.g. 'p 0')\n");
  std::printf("   s         -> Stop & disable motor\n");
  std::printf("   e         -> Re-enable motor\n");
  std::printf("============================================\n\n");

  while (true) {
    std::printf("> ");
    std::fflush(stdout);
    std::string cmd = read_serial_line();
    ec.clear();

    char type = cmd[0];
    double val = (cmd.size() > 1) ? std::atof(cmd.c_str() + 1) : 0.0;

    if (type == 'v' || type == 'V') {
      // Profile Velocity Mode (Mode 3)
      client.write_i8(0x6060, 0x00, 3, ec);
      drive.enable_operation(ec);
      client.write_i32(0x60FF, 0x00, static_cast<int32_t>(val), ec);
      client.write_u16(0x6040, 0x00, 0x000F, ec);
      std::printf("Velocity set to %.0f rpm\n", val);

    } else if (type == 'a' || type == 'A') {
      // Profile Position Mode (Mode 1) - Relative Move
      int32_t delta_inc = static_cast<int32_t>(std::llround(val * counts_per_output_deg));
      client.write_i8(0x6060, 0x00, 1, ec);
      drive.enable_operation(ec);
      client.write_i32(0x607A, 0x00, delta_inc, ec);
      client.write_u16(0x6040, 0x00, 0x006F, ec); // Relative + immediate setpoint prep
      std::this_thread::sleep_for(10ms);
      client.write_u16(0x6040, 0x00, 0x007F, ec); // Rising edge on Bit 4 triggers move
      std::printf("Moving relative %.1f deg (%ld counts)\n", val, (long)delta_inc);

    } else if (type == 'p' || type == 'P') {
      // Profile Position Mode (Mode 1) - Absolute Move
      int32_t target_inc = static_cast<int32_t>(std::llround(val * counts_per_output_deg));
      client.write_i8(0x6060, 0x00, 1, ec);
      drive.enable_operation(ec);
      client.write_i32(0x607A, 0x00, target_inc, ec);
      client.write_u16(0x6040, 0x00, 0x002F, ec); // Absolute + immediate setpoint prep
      std::this_thread::sleep_for(10ms);
      client.write_u16(0x6040, 0x00, 0x003F, ec); // Rising edge on Bit 4 triggers move
      std::printf("Moving to absolute %.1f deg (%ld counts)\n", val, (long)target_inc);

    } else if (type == 's' || type == 'S') {
      client.write_i32(0x60FF, 0x00, 0, ec);
      drive.disable(ec);
      std::printf("Motor stopped and disabled.\n");

    } else if (type == 'e' || type == 'E') {
      drive.enable_operation(ec);
      std::printf("Motor enabled.\n");
    } else {
      std::printf("Unknown command. Use: v , a , p , s, or e\n");
    }
  }
}