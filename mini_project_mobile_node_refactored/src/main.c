/*
 * main.c
 * System initialization and Heartbeat monitoring.
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/bluetooth/bluetooth.h>

#include "common.h"
#include "ble_nus.h"
#include "ble_scan.h"

#define STACKSIZE 2048
#define PRIORITY 7
#define SLEEP_TIME_MS 1000
#define HEARTBEAT_TIME_MS (SLEEP_TIME_MS * 2)

#define HEARTBEAT_NODE DT_ALIAS(led0)

/* Define the shared Message Queue */
K_MSGQ_DEFINE(rssi_msgq, sizeof(struct scan_payload), 10, 4);

static const struct gpio_dt_spec hb = GPIO_DT_SPEC_GET(HEARTBEAT_NODE, gpios);

/* Heartbeat Thread */
void heartbeat(void)
{
    if (!gpio_is_ready_dt(&hb)) {
        return;
    }

    if (gpio_pin_configure_dt(&hb, GPIO_OUTPUT_ACTIVE) < 0) {
        return;
    }

    while (1) {
        gpio_pin_toggle_dt(&hb);
        k_msleep(HEARTBEAT_TIME_MS);
    }
}

K_THREAD_DEFINE(heartbeat_id, STACKSIZE, heartbeat, NULL, NULL, NULL, PRIORITY, 0, 0);

/* Main Application Entry */
int main(void)
{
    int err;

    printk("Initializing Mobile Node...\n");

    err = bt_enable(NULL);
    if (err) {
        printk("Bluetooth init failed (err %d)\n", err);
        return 0;
    }
    printk("Bluetooth initialized.\n");

    err = ble_nus_init();
    if (err) {
        printk("Failed to init BLE NUS (err %d)\n", err);
        return 0;
    }

    err = ble_scan_init();
    if (err) {
        printk("Failed to init BLE Scan (err %d)\n", err);
        return 0;
    }

    printk("Mobile Node completely initialized.\n");

    return 0;
}