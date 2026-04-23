/*
 * ble_nus.c
 */
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/services/nus.h>
#include <string.h>
#include <stdbool.h>

#include "common.h"
#include "ble_nus.h"

#define STACKSIZE 2048
#define PRIORITY 7

#define DEVICE_NAME "Mobile JKS"
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1)

#define MN_RSSI_ID "JKSRSSI"
#define PACKET_ID_LEN      7
#define PACKET_TOTAL_LEN   (PACKET_ID_LEN + NUM_KNOWN_NODES)

static struct bt_conn *current_conn;
static bool adv_restart_pending;

static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

static const struct bt_data sd[] = {
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_NUS_SRV_VAL),
};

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

static void notif_enabled(bool enabled, void *ctx)
{
    printk("NUS Notifications %s by Base Node\n", enabled ? "Enabled" : "Disabled");
}

static struct bt_nus_cb nus_listener = {
    .notif_enabled = notif_enabled,
};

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

int ble_nus_init(void)
{
    int err = bt_nus_cb_register(&nus_listener, NULL);
    if (err) {
        printk("Failed to register NUS callback: %d\n", err);
        return err;
    }

    return start_mobile_advertising();
}

/* NUS Sender Thread */
void nus_sender_thread_fn(void)
{
    struct scan_payload rx_data;
    int err;

    printk("Starting NUS Sender Thread...\n");

    while (1) {
        k_msgq_get(&rssi_msgq, &rx_data, K_FOREVER);

        uint8_t packet[PACKET_TOTAL_LEN];
        memcpy(&packet[0],            MN_RSSI_ID,    PACKET_ID_LEN);
        memcpy(&packet[PACKET_ID_LEN], rx_data.rssis, NUM_KNOWN_NODES);

        err = bt_nus_send(NULL, packet, PACKET_TOTAL_LEN);

        if (err && err != -ENOTCONN && err != -EAGAIN) {
            printk("Failed to send NUS data (err %d)\n", err);
        }
    }
}

K_THREAD_DEFINE(nus_sender_id, STACKSIZE, nus_sender_thread_fn, NULL, NULL, NULL, PRIORITY, 0, 0);