#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/sys/printk.h>
#include <stdint.h>

#include "beacon.h"

#define MFR_ID_0        0x4c
#define MFR_ID_1        0x00

#define IBEACON_TYPE    0x02
#define IBEACON_LENGTH  0x15

#define MFR_MIN_LEN     25

static bool parse_ad_cb(struct bt_data *data, void *user_data)
{
    struct beacon_data *beacon = user_data;

    switch (data->type) {
    case BT_DATA_MANUFACTURER_DATA: {
        if (data->data_len < MFR_MIN_LEN) {
            return true;
        }

        const uint8_t *buf = data->data;

        if (buf[0] != MFR_ID_0 || buf[1] != MFR_ID_1 || 
            buf[2] != IBEACON_TYPE || buf[3] != IBEACON_LENGTH) {
            return true;
        }

        beacon->major = ((uint16_t)buf[20] << 8) | ((uint16_t)buf[21]);
        beacon->minor = ((uint16_t)buf[22] << 8) | ((uint16_t)buf[23]);

        beacon->rssi_1m = (int8_t)buf[24];

        beacon->accepted = true;

        return false;
    }

    default:
        break;
    }

    return true;
}

static void device_found(const bt_addr_le_t *addr, int8_t rssi, uint8_t type,
                         struct net_buf_simple *ad)
{
    ARG_UNUSED(type);

    struct beacon_data beacon = {0};

    bt_data_parse(ad, parse_ad_cb, &beacon);

    if (!beacon.accepted) {
        return;
    }

    beacon.rssi = rssi;

    int err = k_msgq_put(&beacon_msgq, &beacon, K_NO_WAIT);

    if (err) {
        printk("beacon_msgq full\n");
    }
}

int observer_start(void)
{
    struct bt_le_scan_param scan_param = {
        .type = BT_LE_SCAN_TYPE_PASSIVE,
        .options = BT_LE_SCAN_OPT_NONE,
        .interval = BT_GAP_SCAN_FAST_INTERVAL_MIN,
        .window = BT_GAP_SCAN_FAST_WINDOW,
    };

    int err = bt_le_scan_start(&scan_param, device_found);
    if (err) {
        printk("Start scanning failed (err %d)\n", err);
        return err;
    }

    printk("Started scanning...\n");
    return 0;
}