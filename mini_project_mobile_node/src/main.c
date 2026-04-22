/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Mini Project Mobile Node
 *
 * 
 * 
 * 
 */

#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/gpio.h>
#include <string.h>
#include <stdbool.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/services/nus.h>


#define STACKSIZE 1024
#define PRIORITY 7

#define SLEEP_TIME_MS 1000
#define HEARTBEAT_TIME_MS (SLEEP_TIME_MS * 2)
#define AGGREGATION_TIME_MS 500

#define DEVICE_NAME "Mobile JKS"
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1)

#define RSSI_NO_SIGNAL -128

#define MN_RSSI_ID "JKSRSSI"
#define PACKET_ID_LEN      7
#define PACKET_TOTAL_LEN   (PACKET_ID_LEN + NUM_KNOWN_NODES)

#define NUM_KNOWN_NODES (sizeof(static_nodes) / sizeof(static_nodes[0]))

#define HEARTBEAT_NODE DT_ALIAS(led0)

/* ==========================================================================
 * Static node table
 * ========================================================================== */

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

struct scan_payload {
    int8_t rssis[NUM_KNOWN_NODES];
};

static int8_t current_rssis[NUM_KNOWN_NODES];

static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

static const struct bt_data sd[] = {
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_NUS_SRV_VAL),
};

static const struct gpio_dt_spec hb = GPIO_DT_SPEC_GET(HEARTBEAT_NODE, gpios);

static struct bt_conn *current_conn;
static bool adv_restart_pending;

K_MSGQ_DEFINE(rssi_msgq, sizeof(struct scan_payload), 10, 4);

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

    /* Does not match any known iBeacons, ignore */
    if (matched_index == -1) {
        return; 
    }
        
    /* Update the global tracking array with the new RSSI */
    current_rssis[matched_index] = rssi;
    
    printk("Device found: %s (Node %s) | RSSI: %d | Major: %u | Minor: %u\n",
           addr_str, static_nodes[matched_index].name, rssi, 
           static_nodes[matched_index].major, static_nodes[matched_index].minor);
}

static void notif_enabled(bool enabled, void *ctx)
{
    printk("NUS Notifications %s by Base Node\n", enabled ? "Enabled" : "Disabled");
}

struct bt_nus_cb nus_listener = {
    .notif_enabled = notif_enabled,
    // Note: haven't used .received because the mobile node only sends
};

void nus_sender_thread_fn(void)
{
    struct scan_payload rx_data;
    int err;

    printk("Starting NUS Sender Thread...\n");

    while (1) {
        // Wait forever until a payload is pushed to the queue
        k_msgq_get(&rssi_msgq, &rx_data, K_FOREVER);

        // Build the 20-byte packet: 7-byte identifier + 13 RSSI bytes
        uint8_t packet[PACKET_TOTAL_LEN];
        memcpy(&packet[0],            MN_RSSI_ID,    PACKET_ID_LEN);
        memcpy(&packet[PACKET_ID_LEN], rx_data.rssis, NUM_KNOWN_NODES);

        err = bt_nus_send(NULL, packet, PACKET_TOTAL_LEN);

        if (err && err != -ENOTCONN && err != -EAGAIN) {
            printk("Failed to send NUS data (err %d)\n", err);
        }
    }
}

K_THREAD_DEFINE(nus_sender_id, STACKSIZE, nus_sender_thread_fn, NULL, NULL, NULL,
        PRIORITY, 0, 0);


static int start_mobile_advertising(void)
{
    int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1,
                              ad, ARRAY_SIZE(ad),
                              sd, ARRAY_SIZE(sd));

    if (err == -EALREADY) {
        printk("Advertising already running\n");
        return 0;
    }

    if (err) {
        printk("Failed to start advertising (err %d)\n", err);
    } else {
        printk("Advertising started\n");
    }

    return err;
}

static void connected(struct bt_conn *conn, uint8_t err)
{
    if (err) {
        printk("Connection failed (err %u)\n", err);
        return;
    }

    current_conn = bt_conn_ref(conn);
    adv_restart_pending = false;
    printk("Connected to Base Node!\n");
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    printk("Disconnected (reason %u)\n", reason);

    if (current_conn) {
        bt_conn_unref(current_conn);
        current_conn = NULL;
    }

    adv_restart_pending = true;
    printk("Will restart advertising when connection object is recycled\n");
}

static void recycled(void)
{
    if (!adv_restart_pending || current_conn) {
        return;
    }

    printk("Connection object recycled, restarting advertising...\n");

    if (start_mobile_advertising() == 0) {
        adv_restart_pending = false;
    }
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected    = connected,
    .disconnected = disconnected,
    .recycled     = recycled,
};

void scanner_thread_fn(void)
{
    int err;

    struct bt_le_scan_param scan_param = {
        .type       = BT_LE_SCAN_TYPE_ACTIVE,
        .options    = BT_LE_SCAN_OPT_NONE, 
        .interval   = BT_GAP_SCAN_FAST_INTERVAL_MIN,
        .window     = BT_GAP_SCAN_FAST_WINDOW,
    };

    printk("Starting BLE Scanner Thread...\n");

    for (int i = 0; i < NUM_KNOWN_NODES; i++) {
        current_rssis[i] = RSSI_NO_SIGNAL;
    }

    err = bt_nus_cb_register(&nus_listener, NULL);
    if (err) {
        printk("Failed to register NUS callback: %d\n", err);
        return;
    }

    err = bt_enable(NULL);
    if (err) {
        printk("Bluetooth init failed (err %d)\n", err);
        return;
    }

    printk("Bluetooth initialized.\n");

    err = bt_le_scan_start(&scan_param, device_found);
    if (err) {
        printk("Start scanning failed (err %d)\n", err);
        return;
    }

    err = start_mobile_advertising();
    if (err) {
        return;
    }

    printk("Started scanning...\n");

    while (1) {
        // Sleep to allow the scan callback to populate the current_rssis array
        k_msleep(AGGREGATION_TIME_MS);

        struct scan_payload payload;
        
        // Copy current readings into the payload struct
        memcpy(payload.rssis, current_rssis, NUM_KNOWN_NODES);
        
        // Reset the tracker array back to -128 for the next cycle
        for (int i = 0; i < NUM_KNOWN_NODES; i++) {
            current_rssis[i] = RSSI_NO_SIGNAL;
        }

        // Push to the queue (do not wait if the queue is full)
        k_msgq_put(&rssi_msgq, &payload, K_NO_WAIT);
    }

}

K_THREAD_DEFINE(scanner_id, STACKSIZE, scanner_thread_fn, NULL, NULL, NULL,
        PRIORITY, 0, 0);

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

K_THREAD_DEFINE(heartbeat_id, STACKSIZE, heartbeat, NULL, NULL, NULL,
        PRIORITY, 0, 0);