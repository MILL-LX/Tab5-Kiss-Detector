/*
 * SPDX-License-Identifier: MIT
 *
 * Adafruit Mini Thermal Receipt Printer (TTL serial). Only the Tab5's TX is needed: leave the printer's TX
 * unconnected, since it may drive 5 V. Power the printer from its own 5-9 V / 2 A supply, grounds joined.
 *
 * Serial thermal printer on Grove Port A: G54 = TX (white wire), G53 = RX (yellow wire), 3.3 V logic.
 * Port A's pins are normally the external I2C bus, but that is only used by the I2C scan panel, which is not
 * in this build. Do not power the printer from the Grove 5 V pin; use its own supply with a common ground.
 */
#include "hal/hal_esp32.h"
#include <mooncake_log.h>
#include <driver/uart.h>
#include <mutex>

#define PRINTER_UART      UART_NUM_2  // UART1 is the RS-485 port
#define PRINTER_TX_PIN    54
#define PRINTER_RX_PIN    53
#define PRINTER_BAUD      9600  // Mo's Adafruit Mini Thermal Receipt Printer runs at 9600 (per its self-test page; some ship at 19200)
#define PRINTER_TX_BUFFER 4096

static const char* TAG = "printer";
static std::mutex printer_mutex;
static bool printer_ready = false;

static bool printer_init()
{
    if (printer_ready) {
        return true;
    }
    uart_config_t cfg = {
        .baud_rate  = PRINTER_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    // TX buffer large enough for a ticket, so writes return immediately
    if (uart_driver_install(PRINTER_UART, 256, PRINTER_TX_BUFFER, 0, nullptr, 0) != ESP_OK ||
        uart_param_config(PRINTER_UART, &cfg) != ESP_OK ||
        uart_set_pin(PRINTER_UART, PRINTER_TX_PIN, PRINTER_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        mclog::tagError(TAG, "uart init failed");
        return false;
    }
    mclog::tagInfo(TAG, "printer uart{} ready: tx G{}, rx G{}, {} baud", (int)PRINTER_UART, PRINTER_TX_PIN,
                   PRINTER_RX_PIN, PRINTER_BAUD);
    printer_ready = true;
    return true;
}

void HalEsp32::printerWrite(const std::string& data)
{
    std::lock_guard<std::mutex> lock(printer_mutex);
    if (!printer_init()) {
        return;
    }
    int n = uart_write_bytes(PRINTER_UART, data.data(), data.size());
    mclog::tagInfo(TAG, "sent {} bytes", n);
}
