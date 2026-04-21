#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/drivers/gpio.h>
#include <string.h>

#define STACKSIZE 1024
#define PRIORITY 7
#define SLEEP_TIME_MS 1000
#define HEARTBEAT_TIME_MS (SLEEP_TIME_MS * 2)

/* Heartbeat LED setup */
#define HEARTBEAT_NODE DT_ALIAS(led0)
static const struct gpio_dt_spec hb = GPIO_DT_SPEC_GET(HEARTBEAT_NODE, gpios);

/* Structure to hold your known devices */
struct target_node {
    const char *name;
    const char *mac_str;
    uint16_t major;
    uint16_t minor;
};

/* Known devices table */
static const struct target_node known_nodes[] = {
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
#define NUM_KNOWN_NODES (sizeof(known_nodes) / sizeof(known_nodes[0]))

/* Helper to print hex data */
static void print_data_hex(const uint8_t *data, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        printk("%02X ", data[i]);
    }
    printk("\n");
}

/* The Device Found Callback */
static void device_found(const bt_addr_le_t *addr, int8_t rssi,
                         uint8_t type, struct net_buf_simple *ad)
{
    char addr_str[BT_ADDR_LE_STR_LEN];
    bt_addr_le_to_str(addr, addr_str, sizeof(addr_str));

    /* 1. Filter by MAC address */
    const struct target_node *matched_node = NULL;
    for (size_t i = 0; i < NUM_KNOWN_NODES; i++) {
        /* Compare only the first 17 chars to ignore the "(random)" suffix */
        if (strncmp(addr_str, known_nodes[i].mac_str, 17) == 0) {
            matched_node = &known_nodes[i];
            break; /* Found it, stop looking */
        }
    }

    /* 2. If it wasn't in our list, ignore it and return immediately */
    if (!matched_node) {
        return; 
    }

    /* 3. Output results */
    printk("Device found: %s (Node %s) | RSSI: %d | Major: %u | Minor: %u\n",
           addr_str, matched_node->name, rssi, 
           matched_node->major, matched_node->minor);

    printk("Raw AD Data: ");
    print_data_hex(ad->data, ad->len);
}

void scanner_thread_fn(void)
{
    int err;

    struct bt_le_scan_param scan_param = {
        .type       = BT_LE_SCAN_TYPE_ACTIVE,
        .options    = BT_LE_SCAN_OPT_FILTER_DUPLICATE, 
        .interval   = BT_GAP_SCAN_FAST_INTERVAL_MIN,
        .window     = BT_GAP_SCAN_FAST_WINDOW,
    };

    printk("Starting BLE Scanner Thread...\n");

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

    printk("Started scanning...\n");
}

K_THREAD_DEFINE(scanner_id, STACKSIZE, scanner_thread_fn, NULL, NULL, NULL,
        PRIORITY, 0, 0);

void heartbeat(void)
{
    if (!gpio_is_ready_dt(&hb)) {
        printk("Error: Heartbeat LED not ready\n");
        return;
    }

    if (gpio_pin_configure_dt(&hb, GPIO_OUTPUT_ACTIVE) < 0) {
        printk("Error: Heartbeat LED configure failed\n");
        return;
    }

    while (1) {
        gpio_pin_toggle_dt(&hb);
        k_msleep(HEARTBEAT_TIME_MS);
    }
}

K_THREAD_DEFINE(heartbeat_id, STACKSIZE, heartbeat, NULL, NULL, NULL,
        PRIORITY, 0, 0);