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

struct static_node {
    const char *name;
    const char *mac_addr;
    uint16_t major;
    uint16_t minor;
};

static const struct static_node static_nodes[] = {
    {"4011-A", "F5:75:FE:85:34:67", 2753,  32998},
    {"4011-B", "E5:73:87:06:1E:86", 32975, 20959},
    {"4011-C", "CA:99:9E:FD:98:B1", 26679, 40363},
    {"4011-D", "CB:1B:89:82:FF:FE", 41747, 38800},
    {"4011-E", "D4:D2:A0:A4:5C:AC", 30679, 51963},
    {"4011-F", "C1:13:27:E9:B7:7C", 6195,  18394},
    {"4011-G", "F1:04:48:06:39:A0", 30525, 30544},
    {"4011-H", "CA:0C:E0:DB:CE:60", 57395, 28931},
    {"4011-I", "D4:7F:D4:7C:20:13", 60345, 49995},
    {"4011-J", "F7:0B:21:F1:C8:E1", 12249, 30916},
    {"4011-K", "FD:E0:8D:FA:3E:4A", 36748, 11457},
    {"4011-L", "EE:32:F7:28:FA:AC", 27564, 27589},
    {"4011-M", "F7:3B:46:A8:D7:2C", 49247, 52925}
};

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
            printk("Beacon %s | MAC: %s | major: %u | minor: %u | RSSI: %d dBm\n",
                   static_nodes[i].name,
                   static_nodes[i].mac_addr,
                   static_nodes[i].major,
                   static_nodes[i].minor,
                   rssi);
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