#include "serial_gui.h"
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <string.h>

// Binds to standard Zephyr console UART
const struct device *uart_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));

void serial_gui_send_json(const char *json_string) {
    if (!device_is_ready(uart_dev)) {
        return;
    }

    // Send the raw JSON string bytes
    for (int i = 0; i < strlen(json_string); i++) {
        uart_poll_out(uart_dev, json_string[i]);
    }
    
    // Add a newline so Python's readline() triggers
    uart_poll_out(uart_dev, '\n');
}