#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/gpio.h>

#include "common.h"
#include "ble_nus_central.h"
#include "kf2d.h"
#include "calc.h"

#define STACKSIZE 1024
#define PRIORITY 7
#define SLEEP_TIME_MS 1000
#define HEARTBEAT_TIME_MS (SLEEP_TIME_MS * 2)

#define HEARTBEAT_NODE DT_ALIAS(led0)
static const struct gpio_dt_spec hb = GPIO_DT_SPEC_GET(HEARTBEAT_NODE, gpios);

int main(void)
{
    // 1. Initialize linked list (with all ibeacons added)
    sys_dlist_init(&active_ibeacons);
    for (int i = 0; i < NUM_KNOWN_NODES; i++) {
        sys_dnode_init(&ibeacon_nodes[i].link);
        ibeacon_nodes[i].metadata_entry = &static_nodes[i];

        k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);
        sys_dlist_append(&active_ibeacons, &ibeacon_nodes[i].link); // add node to back of linked list
        // build_matrix_A();
        k_mutex_unlock(&ibeacon_state_mutex);
    }

    // 2. Initialize Bluetooth Subsystem
    ble_nus_central_init();

    // 3. Initialise kf2d library
    // calc_kf2d_init();

    printk("Base Node initialized.\n");
    return 0;
}

void heartbeat(void)
{
    if (!gpio_is_ready_dt(&hb) || gpio_pin_configure_dt(&hb, GPIO_OUTPUT_ACTIVE) < 0) {
        return;
    }

    while (1) {
        gpio_pin_toggle_dt(&hb);
        k_msleep(HEARTBEAT_TIME_MS);
    }
}

K_THREAD_DEFINE(heartbeat_id, STACKSIZE, heartbeat, NULL, NULL, NULL, PRIORITY, 0, 0);