#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/printk.h>

#include "common.h"
#include "json_utils.h"
#include "serial_gui.h"

#define STACK_SIZE 2048
#define PRIORITY 5
#define MSG_SIZE 2048

const struct device *const uart_dev = DEVICE_DT_GET_ONE(zephyr_cdc_acm_uart);

static void wait_for_uart_ready(void)
{
    while (!device_is_ready(uart_dev)) {
        printk("Waiting for CDC ACM device...\n");
        k_sleep(K_MSEC(500));
    }

    printk("CDC ACM device ready\n");
}

void serial_gui_send_json(const char *json_string)
{
    for (int i = 0; json_string[i] != '\0'; i++) {
        uart_poll_out(uart_dev, json_string[i]);
    }

    uart_poll_out(uart_dev, '\n');
}

void usb_localise_thread(void *p1, void *p2, void *p3)
{
    int ret;
    struct location_data location;
    static char msg[MSG_SIZE];

    wait_for_uart_ready();

    while (1) {
        k_msgq_get(&location_msgq, &location, K_FOREVER);

        ret = encode_location_json(&location, msg, sizeof(msg));

        if (ret < 0) {
            printk("error encoding location json: %d\n", ret);
            continue;
        }

        serial_gui_send_json(msg);
    }
}

void usb_sniffer_thread(void *p1, void *p2, void *p3)
{
    int ret;
    struct sniffer_data sniffer;
    static char msg[MSG_SIZE];

    wait_for_uart_ready();

    while (1) {
        k_msgq_get(&sniffer_msgq, &sniffer, K_FOREVER);

        ret = encode_sniffer_json(&sniffer, msg, sizeof(msg));

        if (ret < 0) {
            printk("error encoding sniffer json: %d\n", ret);
            continue;
        }

        serial_gui_send_json(msg);
    }
}

K_THREAD_DEFINE(usb_thread1, STACK_SIZE, usb_localise_thread, NULL, NULL, NULL, PRIORITY, 0, 0);
K_THREAD_DEFINE(usb_thread2, STACK_SIZE, usb_sniffer_thread, NULL, NULL, NULL, PRIORITY, 0, 0);

// Testing purposes only
// Use to test gui with simulated data incase hardware isnt working

/** 
void test_comms_thread(void *p1, void *p2, void *p3) {
    int x = 0;

    struct location_data location = {
        .x_est = 0,
        .y_est = 0,
        .timestamp = 0
    };

    while (1) {
        switch (x) {
            case 0:
                location.x_est = (int)(0.503244 * 1000000);
                location.y_est = (int)(0.503223 * 1000000);
                location.timestamp = k_uptime_get();
                x = 1;
                break;

            case 1:
                location.x_est = (int)(1.573434 * 1000000);
                location.y_est = (int)(2.032553 * 1000000);
                location.timestamp = k_uptime_get();
                x = 2;
                break;

            case 2:
                location.x_est = (int)(3.052343 * 1000000);
                location.y_est = (int)(4.344543 * 1000000);
                location.timestamp = k_uptime_get();
                x = 3;
                break;

            case 3:
                location.x_est = (int)(2.654566 * 1000000);
                location.y_est = (int)(6.564647 * 1000000);
                location.timestamp = k_uptime_get();
                x = 4;
                break;

            case 4:
                location.x_est = (int)(0.80 * 1000000);
                location.y_est = (int)(8.00 * 1000000);
                location.timestamp = k_uptime_get();
                x = 0;
                break;

            default:
                x = 0;
                break;
        }

        k_msgq_put(&location_msgq, &location, K_NO_WAIT);
        k_msleep(500);
    }
}

K_THREAD_DEFINE(main_thread, STACK_SIZE, test_comms_thread, NULL, NULL, NULL, PRIORITY, 0, 0);

*/