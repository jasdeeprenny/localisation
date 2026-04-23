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

#define STACKSIZE 2048
#define PRIORITY 7
#define AGGREGATION_TIME_MS 500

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

/* Ensure node count matches the buffer definitions in common.h */
BUILD_ASSERT(ARRAY_SIZE(static_nodes) == NUM_KNOWN_NODES, "Node count mismatch");

static int8_t current_rssis[NUM_KNOWN_NODES];
K_MUTEX_DEFINE(rssi_mutex);
K_SEM_DEFINE(scan_sem, 0, 1);

static void device_found(const bt_addr_le_t *addr, int8_t rssi,
                         uint8_t type, struct net_buf_simple *ad)
{
    char addr_str[BT_ADDR_LE_STR_LEN];
    bt_addr_le_to_str(addr, addr_str, sizeof(addr_str));

    int matched_index = -1;
    for (size_t i = 0; i < NUM_KNOWN_NODES; i++) {
        if (strncmp(addr_str, static_nodes[i].mac_addr, 17) == 0) {
            matched_index = i;
            break;
        }
    }

    if (matched_index == -1) {
        return; 
    }
        
    k_mutex_lock(&rssi_mutex, K_FOREVER);
    current_rssis[matched_index] = rssi;
    k_mutex_unlock(&rssi_mutex);
}

int ble_scan_init(void)
{
    struct bt_le_scan_param scan_param = {
        .type       = BT_LE_SCAN_TYPE_ACTIVE,
        .options    = BT_LE_SCAN_OPT_NONE, 
        .interval   = BT_GAP_SCAN_FAST_INTERVAL_MIN,
        .window     = BT_GAP_SCAN_FAST_WINDOW,
    };

    int err = bt_le_scan_start(&scan_param, device_found);
    if (err) {
        printk("Start scanning failed (err %d)\n", err);
        return err;
    }

    printk("Started BLE scanning...\n");
    k_sem_give(&scan_sem); /* Unblock aggregation thread */
    
    return 0;
}

/* Scanner Aggregation Thread */
void scanner_thread_fn(void)
{
    for (int i = 0; i < NUM_KNOWN_NODES; i++) {
        current_rssis[i] = RSSI_NO_SIGNAL;
    }

    /* Wait for main to initialize BLE and start the scan */
    k_sem_take(&scan_sem, K_FOREVER);
    printk("Starting BLE Scanner Aggregation Thread...\n");

    while (1) {
        k_msleep(AGGREGATION_TIME_MS);

        struct scan_payload payload;
        
        k_mutex_lock(&rssi_mutex, K_FOREVER);
        memcpy(payload.rssis, current_rssis, NUM_KNOWN_NODES);
        for (int i = 0; i < NUM_KNOWN_NODES; i++) {
            current_rssis[i] = RSSI_NO_SIGNAL;
        }
        k_mutex_unlock(&rssi_mutex);

        k_msgq_put(&rssi_msgq, &payload, K_NO_WAIT);
    }
}

K_THREAD_DEFINE(scanner_id, STACKSIZE, scanner_thread_fn, NULL, NULL, NULL, PRIORITY, 0, 0);