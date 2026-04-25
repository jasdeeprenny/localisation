#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/printk.h>

#include "common.h"
#include "json_utils.h"
#include "serial_gui.h"

#define STACK_SIZE 4096
#define PRIORITY 5
#define MSG_SIZE 1024

// USB CDC ACM device (USB serial to PC)
const struct device *const uart_dev = DEVICE_DT_GET_ONE(zephyr_cdc_acm_uart);

void serial_gui_send_json(const char *json_string) {

    for (int i = 0; json_string[i] != '\0'; i++) {
    	uart_poll_out(uart_dev, json_string[i]);
	}

    uart_poll_out(uart_dev, '\n');
    
}

void usb_comm_thread(void)
{
    int ret;
    struct location_data location;

    while (!device_is_ready(uart_dev)) {
        printk("Waiting for CDC ACM device...\n");
        k_sleep(K_MSEC(500));
    }

    printk("CDC ACM device ready\n");

    while (1) {
        k_msgq_get(&location_msgq, &location, K_FOREVER);

        char msg[MSG_SIZE];

        ret = encode_location_json(&location, msg, sizeof(msg));

        if (ret < 0) {
            printk("error encoding c struct to json\n");
            continue;
        }

        serial_gui_send_json(msg);
    }
}

K_THREAD_DEFINE(usb_thread, STACK_SIZE, usb_comm_thread, NULL, NULL, NULL, PRIORITY, 0, 0);
