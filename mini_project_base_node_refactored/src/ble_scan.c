/*
 * ble_scan.c
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/sys/util.h>
#include <string.h>

#include "common.h"
#include "ble_scan.h"

static void device_found(const bt_addr_le_t *addr, int8_t rssi,
                         uint8_t type, struct net_buf_simple *ad)
{
    ARG_UNUSED(type);
    ARG_UNUSED(ad);

    /*
     * Only print when sniffer mode is active.
     * base sniff    -> k_sem_give(&sniffer_mode_sem)
     * base idle     -> k_sem_take(&sniffer_mode_sem, K_NO_WAIT)
     * base localise -> k_sem_take(&sniffer_mode_sem, K_NO_WAIT)
     */
    if (k_sem_count_get(&sniffer_mode_sem) == 0) {
        return;
    }
    printk("I MEADE IT HE\n"); 

    char addr_str[BT_ADDR_LE_STR_LEN];
    bt_addr_le_to_str(addr, addr_str, sizeof(addr_str));

    for (size_t i = 0; i < NUM_KNOWN_NODES; i++) {
        if (strncmp(addr_str, static_nodes[i].mac_addr, 17) == 0) {
            struct sniffer_data msg = {
                .type = "sniffer",
                .name = static_nodes[i].name,
                .mac_addr = static_nodes[i].mac_addr,
                .major = static_nodes[i].major,
                .minor = static_nodes[i].minor,
                .rssi = rssi,
                .timestamp = k_uptime_get(),
            };

            k_msgq_put(&sniffer_msgq, &msg, K_NO_WAIT);
            return;
        }
    }
     
}

int ble_scan_init(void)
{
    int err = bt_enable(NULL);
    if (err && err != -EALREADY) {
        printk("Bluetooth init failed (err %d)\n", err);
        return err;
    }
    
    struct bt_le_scan_param scan_param = {
        .type       = BT_LE_SCAN_TYPE_ACTIVE,
        .options    = BT_LE_SCAN_OPT_NONE,
        .interval   = BT_GAP_SCAN_FAST_INTERVAL_MIN,
        .window     = BT_GAP_SCAN_FAST_WINDOW,
    };

    err = bt_le_scan_start(&scan_param, device_found);
    if (err) {
        printk("Start scanning failed (err %d)\n", err);
        return err;
    }

    printk("Started BLE scanning...\n");

    return 0;
}