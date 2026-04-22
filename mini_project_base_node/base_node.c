#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/shell/shell.h>
#include <zephyr/drivers/gpio.h>
#include <string.h>
#include <math.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/services/nus.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/dlist.h>

#define STACKSIZE 1024
#define PRIORITY 7
#define SLEEP_TIME_MS 1000
#define HEARTBEAT_TIME_MS (SLEEP_TIME_MS * 2)
#define RSSI_NO_SIGNAL -128
#define TARGET_DEVICE_NAME "Mobile JKS"
#define RSSI_A_VAL	-40.0f
#define RSSI_N_VAL	3.5f

/* Heartbeat LED setup */
#define HEARTBEAT_NODE DT_ALIAS(led0)
static const struct gpio_dt_spec hb = GPIO_DT_SPEC_GET(HEARTBEAT_NODE, gpios);

struct static_node {
    const char *name;
    const char *mac_addr;
    uint16_t major;
    uint16_t minor;
	float x;
	float y;
};

static const struct static_node static_nodes[] = {
    {"4011-A", "F5:75:FE:85:34:67", 2753,  32998, 0.0f, 0.0f},
    {"4011-B", "E5:73:87:06:1E:86", 32975, 20959, 0.0f, 1.0f},
    {"4011-C", "CA:99:9E:FD:98:B1", 26679, 40363, 0.0f, 2.0f},
    {"4011-D", "CB:1B:89:82:FF:FE", 41747, 38800, 1.0f, 2.0f},
    {"4011-E", "D4:D2:A0:A4:5C:AC", 30679, 51963, 2.0f, 2.0f},
    {"4011-F", "C1:13:27:E9:B7:7C", 6195,  18394, 3.0f, 2.0f},
    {"4011-G", "F1:04:48:06:39:A0", 30525, 30544, 4.0f, 2.0f},
    {"4011-H", "CA:0C:E0:DB:CE:60", 57395, 28931, 4.0f, 1.0f},
    {"4011-I", "D4:7F:D4:7C:20:13", 60345, 49995, 4.0f, 0.0f},
    {"4011-J", "F7:0B:21:F1:C8:E1", 12249, 30916, 3.0f, 0.0f},
    {"4011-K", "FD:E0:8D:FA:3E:4A", 36748, 11457, 2.0f, 0.0f},
    {"4011-L", "EE:32:F7:28:FA:AC", 27564, 27589, 1.0f, 0.0f},
    {"4011-M", "F7:3B:46:A8:D7:2C", 49247, 52925, 2.0f, 1.0f}
};

#define NUM_KNOWN_NODES (sizeof(static_nodes) / sizeof(static_nodes[0]))

// app struct wrapping sys_dnode_t
struct active_ibeacon_node {
	sys_dnode_t link;
	const struct static_node *metadata_entry;
	float rssi_dist;
};

// define sys_dlist_t
static sys_dlist_t active_ibeacons;

// store global table of ibeacon node instances for persistance
static struct active_ibeacon_node ibeacon_nodes[NUM_KNOWN_NODES];

// store global matrix A and vector b
static float matrix_A[NUM_KNOWN_NODES - 1][2];
static float vector_B[NUM_KNOWN_NODES - 1];
static int matrix_A_rows;	// curr num of active/meaningful rows in A and b to use

static bool build_matrix_A(void);

/**
 * helper function converting raw rssi values -> distance values
 * 
 * Core model: RSSI = A - 10*n*log10(d) + noise(scenario)
 * Inverse: d = 10 ** ((A - RSSI) / (10*n))
*/
static void rssi_to_dist(const int8_t *rssi_array) {
	for (int i = 0; i < NUM_KNOWN_NODES; i++) {
		if (sys_dnode_is_linked(&ibeacon_nodes[i].link)) {
			ibeacon_nodes[i].rssi_dist = powf(10.0f, (RSSI_A_VAL - (float)rssi_array[i]) / (10.0f * RSSI_N_VAL));
			printk("rssi [%d] --> dist [%f]", rssi_array[i], ibeacon_nodes[i].rssi_dist);
		}
	}
	return;
}

static void build_vector_b(void) {

	// check if linked list is not empty (head node is not none)
	struct active_ibeacon_node *ref;
	if (sys_dlist_is_empty(&active_ibeacons)) {
		printk("No ibeacon nodes added\n");
		return;
	}
	ref = SYS_DLIST_PEEK_HEAD_CONTAINER(&active_ibeacons, ref, link);	// used as reference beacon in calcs

	struct active_ibeacon_node *node;	// iteration variable
	int index = 0;
	SYS_DLIST_FOR_EACH_CONTAINER(&active_ibeacons, node, link) {
		if (node == ref) {
			continue;	// don't include referece beacon in matrix
		}

		float ri = node->rssi_dist;
		float rk = ref->rssi_dist;
		float xi = node->metadata_entry->x;
		float yi = node->metadata_entry->y;
		float xk = ref->metadata_entry->x;
		float yk = ref->metadata_entry->y;

		vector_B[index] =
			(ri * ri)
			- (rk * rk)
			- (xi * xi)
			- (yi * yi)
			+ (xk * xk)
			+ (yk * yk);

		index++;
	}

    if (index == 0) {
        printk("Not enough ibeacon nodes to build vector B.\n");
		return;
    }

    matrix_A_rows = index;
    return;
}

static void estimate_location_ls(void) {
	// x = (A^T * A)^-1 * A^Tb

	// calculate A^T * A
	float matrix_AtA[2][2] = {0};
	for (int i = 0; i < matrix_A_rows; i++) {
		matrix_AtA[0][0] += matrix_A[i][0] * matrix_A[i][0];
		matrix_AtA[0][1] += matrix_A[i][0] * matrix_A[i][1];
		matrix_AtA[1][1] += matrix_A[i][1] * matrix_A[i][1];
	}
	matrix_AtA[1][0] = matrix_AtA[0][1];

	// calculate determinant of 2x2 (ad - bc)
	float detAtA = (matrix_AtA[0][0] * matrix_AtA[1][1]) - (matrix_AtA[0][1] * matrix_AtA[1][0]);
	if (detAtA == 0) {
		printk("Matrix AtA is not invertible: det(AtA) = 0\n");
	}

	// invert matrix_AtA
	float matrix_invAtA[2][2];

	matrix_invAtA[0][0] =  matrix_AtA[1][1] / detAtA;
    matrix_invAtA[0][1] = -matrix_AtA[0][1] / detAtA;
    matrix_invAtA[1][0] = -matrix_AtA[1][0] / detAtA;
    matrix_invAtA[1][1] =  matrix_AtA[0][0] / detAtA;

    // calculate A^T * b
    float vector_Atb[2] = {0};

    for (int i = 0; i < matrix_A_rows; i++) {
        vector_Atb[0] += matrix_A[i][0] * vector_B[i];
        vector_Atb[1] += matrix_A[i][1] * vector_B[i];
    }

    // calculate x = (A^T A)^-1 * (A^T b)
    float x_est = (matrix_invAtA[0][0] * vector_Atb[0]) +
             (matrix_invAtA[0][1] * vector_Atb[1]);

    float y_est = (matrix_invAtA[1][0] * vector_Atb[0]) +
             (matrix_invAtA[1][1] * vector_Atb[1]);

	printk("LSE location estimate (x, y): (%f, %f)\n", x_est, y_est);
}

/* ==========================================================================
 * State
 * ========================================================================== */

static struct bt_conn *default_conn;

static struct bt_uuid_128 discover_uuid;
static struct bt_gatt_discover_params discover_params;
static struct bt_gatt_subscribe_params subscribe_params;

static uint16_t nus_rx_handle; /* Handle for writing to peripheral's RX */

/* ==========================================================================
 * GATT Notification Callback
 * ========================================================================== */

static uint8_t notify_func(struct bt_conn *conn,
               struct bt_gatt_subscribe_params *params,
               const void *data, uint16_t length)
{
    if (!data) {
        printk("Unsubscribed\n");
        params->value_handle = 0U;
        return BT_GATT_ITER_STOP;
    }

    /* Verify we received our 13-byte array */
    if (length == NUM_KNOWN_NODES) {
        const int8_t *rssi_array = (const int8_t *)data;
        
        printk("\n--- Received Scan from Mobile Node ---\n");
        for (int i = 0; i < NUM_KNOWN_NODES; i++) {
            /* Only print beacons that were actually detected */
            if (rssi_array[i] != RSSI_NO_SIGNAL) {
                printk("Node %s: %d dBm\n", static_nodes[i].name, rssi_array[i]);
            }
        }
        printk("--------------------------------------\n");

		rssi_to_dist(rssi_array);
		build_vector_b();
		if (build_matrix_A() == true) {
			estimate_location_ls();
		}

    } else {
        printk("Received %u bytes (Unexpected size)\n", length);
    }

    return BT_GATT_ITER_CONTINUE;
}

/* ==========================================================================
 * GATT Discovery Callback
 *
 * Discovery proceeds in three stages:
 *   1. Discover NUS primary service
 *   2. Discover the TX characteristic (the one we subscribe to)
 *   3. Discover the CCC descriptor and subscribe to notifications
 * ========================================================================== */

static uint8_t discover_func(struct bt_conn *conn,
			     const struct bt_gatt_attr *attr,
			     struct bt_gatt_discover_params *params)
{
	int err;

	if (!attr) {
		printk("Discovery complete (no more attributes)\n");
		(void)memset(params, 0, sizeof(*params));
		return BT_GATT_ITER_STOP;
	}

	printk("[ATTR] handle %u\n", attr->handle);

	/* Stage 1: Found NUS Service -> discover the TX characteristic */
	if (!bt_uuid_cmp(discover_params.uuid,
			 BT_UUID_DECLARE_128(BT_UUID_NUS_SRV_VAL))) {

		printk("NUS Service found\n");

		memcpy(&discover_uuid,
		       BT_UUID_DECLARE_128(BT_UUID_NUS_TX_CHAR_VAL),
		       sizeof(discover_uuid));
		discover_params.uuid = &discover_uuid.uuid;
		discover_params.start_handle = attr->handle + 1;
		discover_params.type = BT_GATT_DISCOVER_CHARACTERISTIC;

		err = bt_gatt_discover(conn, &discover_params);
		if (err) {
			printk("TX char discover failed (err %d)\n", err);
		}

	/* Stage 2: Found TX characteristic -> discover its CCC descriptor */
	} else if (!bt_uuid_cmp(discover_params.uuid,
				BT_UUID_DECLARE_128(BT_UUID_NUS_TX_CHAR_VAL))) {

		printk("NUS TX Characteristic found\n");

		subscribe_params.value_handle =
			bt_gatt_attr_value_handle(attr);

		/* Now find the CCC descriptor */
		memcpy(&discover_uuid, BT_UUID_GATT_CCC,
		       sizeof(struct bt_uuid_16));
		discover_params.uuid = &discover_uuid.uuid;
		discover_params.start_handle = attr->handle + 2;
		discover_params.type = BT_GATT_DISCOVER_DESCRIPTOR;

		err = bt_gatt_discover(conn, &discover_params);
		if (err) {
			printk("CCC discover failed (err %d)\n", err);
		}

	/* Stage 3: Found CCC descriptor -> subscribe to notifications */
	} else {
		printk("CCC found, subscribing to notifications\n");

		subscribe_params.notify = notify_func;
		subscribe_params.value = BT_GATT_CCC_NOTIFY;
		subscribe_params.ccc_handle = attr->handle;

		err = bt_gatt_subscribe(conn, &subscribe_params);
		if (err && err != -EALREADY) {
			printk("Subscribe failed (err %d)\n", err);
		} else {
			printk("Subscribed to NUS TX notifications\n");
		}
	}

	return BT_GATT_ITER_STOP;
}

/* ==========================================================================
 * GATT Write (for sending data to peripheral's RX characteristic)
 * ========================================================================== */

static void write_func(struct bt_conn *conn, uint8_t err,
		       struct bt_gatt_write_params *params)
{
	if (err) {
		printk("Write failed (err %u)\n", err);
	} else {
		printk("Write complete (%u bytes)\n", params->length);
	}
}

static struct bt_gatt_write_params write_params;

static int nus_send(const uint8_t *data, uint16_t len)
{
	if (!default_conn) {
		printk("Not connected\n");
		return -ENOTCONN;
	}

	if (nus_rx_handle == 0) {
		printk("NUS RX handle not discovered\n");
		return -EINVAL;
	}

	write_params.func = write_func;
	write_params.handle = nus_rx_handle;
	write_params.offset = 0;
	write_params.data = data;
	write_params.length = len;

	return bt_gatt_write(default_conn, &write_params);
}

/* ==========================================================================
 * NUS RX Handle Discovery
 *
 * After subscribing to TX notifications, we also discover the RX
 * characteristic so we can write data to the peripheral.
 * ========================================================================== */

static struct bt_uuid_128 rx_discover_uuid;
static struct bt_gatt_discover_params rx_discover_params;

static uint8_t rx_discover_func(struct bt_conn *conn,
				const struct bt_gatt_attr *attr,
				struct bt_gatt_discover_params *params)
{
	if (!attr) {
		printk("NUS RX characteristic not found\n");
		(void)memset(params, 0, sizeof(*params));
		return BT_GATT_ITER_STOP;
	}

	nus_rx_handle = bt_gatt_attr_value_handle(attr);
	printk("NUS RX Characteristic found (handle %u) - ready to send\n",
		nus_rx_handle);

	return BT_GATT_ITER_STOP;
}

static void discover_nus_rx(struct bt_conn *conn)
{
	int err;

	memcpy(&rx_discover_uuid,
	       BT_UUID_DECLARE_128(BT_UUID_NUS_RX_CHAR_VAL),
	       sizeof(rx_discover_uuid));

	rx_discover_params.uuid = &rx_discover_uuid.uuid;
	rx_discover_params.func = rx_discover_func;
	rx_discover_params.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE;
	rx_discover_params.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE;
	rx_discover_params.type = BT_GATT_DISCOVER_CHARACTERISTIC;

	err = bt_gatt_discover(conn, &rx_discover_params);
	if (err) {
		printk("RX discover failed (err %d)\n", err);
	}
}

/* ==========================================================================
 * Scanning
 * ========================================================================== */

static void start_scan(void);

/* Check if the advertisement packet contains the name "Mobile Node" */
static bool parse_ad_for_name(struct bt_data *data, void *user_data)
{
    bool *found = user_data;

    if (data->type == BT_DATA_NAME_COMPLETE || data->type == BT_DATA_NAME_SHORTENED) {
        if (data->data_len == strlen(TARGET_DEVICE_NAME) &&
            memcmp(data->data, TARGET_DEVICE_NAME, data->data_len) == 0) {
            *found = true;
            return false; /* Found it, stop parsing */
        }
    }
    return true; /* Keep parsing */
}

static void device_found(const bt_addr_le_t *addr, int8_t rssi, uint8_t type,
             struct net_buf_simple *ad)
{
    char addr_str[BT_ADDR_LE_STR_LEN];
    int err;

    if (default_conn) {
        return;
    }

    /* Accept connectable adverts and their scan responses */
    if (type != BT_GAP_ADV_TYPE_ADV_IND &&
        type != BT_GAP_ADV_TYPE_ADV_DIRECT_IND &&
        type != BT_GAP_ADV_TYPE_SCAN_RSP) {
        return;
    }

    /* Check if this packet contains the name "Mobile Node" */
    bool is_target_node = false;
    bt_data_parse(ad, parse_ad_for_name, &is_target_node);
    
    /* If it is not our specific mobile node, ignore it entirely */
    if (!is_target_node) {
        return;
    }

    bt_addr_le_to_str(addr, addr_str, sizeof(addr_str));
    printk("Found OUR Mobile Node: %s (RSSI %d)\n", addr_str, rssi);

    if (bt_le_scan_stop()) {
        return;
    }

    err = bt_conn_le_create(addr, BT_CONN_LE_CREATE_CONN,
                BT_LE_CONN_PARAM_DEFAULT, &default_conn);
    if (err) {
        printk("Create conn to %s failed (%d)\n", addr_str, err);
        start_scan();
    }
}

static void start_scan(void)
{
	int err;

	struct bt_le_scan_param scan_param = {
		.type     = BT_LE_SCAN_TYPE_ACTIVE,
		.options  = BT_LE_SCAN_OPT_NONE,
		.interval = BT_GAP_SCAN_FAST_INTERVAL,
		.window   = BT_GAP_SCAN_FAST_WINDOW,
	};

	err = bt_le_scan_start(&scan_param, device_found);
	if (err) {
		printk("Scanning failed to start (err %d)\n", err);
		return;
	}

	printk("Scanning for NUS peripherals...\n");
}

/* ==========================================================================
 * Data Length Extension and MTU Exchange
 *
 * These are two separate negotiations:
 *   1. DLE  -- over-the-air packet size (bt_conn_le_data_len_update)
 *   2. MTU  -- GATT payload size        (bt_gatt_exchange_mtu)
 * Both must be requested; each result is min(ours, theirs).
 * ========================================================================== */

static void update_data_length(struct bt_conn *conn)
{
	int err;
	struct bt_conn_le_data_len_param dl_param = {
		.tx_max_len = BT_GAP_DATA_LEN_MAX,
		.tx_max_time = BT_GAP_DATA_TIME_MAX,
	};

	err = bt_conn_le_data_len_update(conn, &dl_param);
	if (err) {
		printk("Data length update failed (err %d)\n", err);
	}
}

static void on_le_data_len_updated(struct bt_conn *conn,
				   struct bt_conn_le_data_len_info *info)
{
	printk("Data length updated: TX %u bytes (%u us), RX %u bytes (%u us)\n",
		info->tx_max_len, info->tx_max_time,
		info->rx_max_len, info->rx_max_time);
}

static void mtu_exchange_cb(struct bt_conn *conn, uint8_t err,
			    struct bt_gatt_exchange_params *params)
{
	if (err) {
		printk("MTU exchange failed (err %u)\n", err);
	} else {
		uint16_t payload_mtu = bt_gatt_get_mtu(conn) - 3;

		printk("MTU exchange successful: ATT MTU %u, payload %u bytes\n",
			bt_gatt_get_mtu(conn), payload_mtu);
	}
}

static struct bt_gatt_exchange_params mtu_exchange_params = {
	.func = mtu_exchange_cb,
};

/* ==========================================================================
 * Connection Callbacks
 * ========================================================================== */

static void connected(struct bt_conn *conn, uint8_t conn_err)
{
	char addr[BT_ADDR_LE_STR_LEN];
	int err;

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));

	if (conn_err) {
		printk("Failed to connect to %s (err %u)\n", addr, conn_err);
		bt_conn_unref(default_conn);
		default_conn = NULL;
		start_scan();
		return;
	}

	printk("Connected: %s", addr);

	/* Request data length extension (over-the-air packet size) */
	update_data_length(conn);

	/* Request MTU exchange (GATT payload size) */
	err = bt_gatt_exchange_mtu(conn, &mtu_exchange_params);
	if (err) {
		printk("MTU exchange request failed (err %d)\n", err);
	}

	/* Start discovering NUS service */
	memcpy(&discover_uuid,
	       BT_UUID_DECLARE_128(BT_UUID_NUS_SRV_VAL),
	       sizeof(discover_uuid));
	discover_params.uuid = &discover_uuid.uuid;
	discover_params.func = discover_func;
	discover_params.start_handle = BT_ATT_FIRST_ATTRIBUTE_HANDLE;
	discover_params.end_handle = BT_ATT_LAST_ATTRIBUTE_HANDLE;
	discover_params.type = BT_GATT_DISCOVER_PRIMARY;

	err = bt_gatt_discover(conn, &discover_params);
	if (err) {
		printk("Service discover failed (err %d)\n", err);
		return;
	}

	/* Also discover the RX characteristic for sending data */
	discover_nus_rx(conn);
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
	char addr[BT_ADDR_LE_STR_LEN];

	bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
	printk("Disconnected: %s (reason 0x%02x)\n", addr, reason);

	if (default_conn != conn) {
		return;
	}

	bt_conn_unref(default_conn);
	default_conn = NULL;
	nus_rx_handle = 0;

	printk("Restarting scan...\n");
	start_scan();
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected,
	.disconnected = disconnected,
	.le_data_len_updated = on_le_data_len_updated,
};

static int cmd_send(const struct shell *sh, size_t argc, char **argv)
{
	if (argc < 2) {
		shell_error(sh, "Usage: nus send <string>");
		return -EINVAL;
	}

	const char *msg = argv[1];
	int err = nus_send(msg, strlen(msg));

	if (err) {
		shell_error(sh, "Send failed (err %d)", err);
	} else {
		shell_print(sh, "Sent %zu bytes", strlen(msg));
	}

	return err;
}

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	if (default_conn) {
		char addr[BT_ADDR_LE_STR_LEN];

		bt_addr_le_to_str(bt_conn_get_dst(default_conn),
				  addr, sizeof(addr));
		shell_print(sh, "Connected to %s", addr);
		shell_print(sh, "  NUS TX subscribed: %s",
			    subscribe_params.value_handle ? "yes" : "no");
		shell_print(sh, "  NUS RX handle:     %s",
			    nus_rx_handle ? "discovered" : "not found");
		shell_print(sh, "  MTU:               %u",
			    bt_gatt_get_mtu(default_conn));
	} else {
		shell_print(sh, "Not connected (scanning)");
	}

	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(nus_cmds,
	SHELL_CMD_ARG(send, NULL,
		      "Send a string to the peripheral\n"
		      "Usage: nus send <string>",
		      cmd_send, 2, 0),
	SHELL_CMD(status, NULL,
		  "Show NUS connection status",
		  cmd_status),
	SHELL_SUBCMD_SET_END);

SHELL_CMD_REGISTER(nus, &nus_cmds, "NUS Central commands", NULL);

static bool build_matrix_A(void) {
	// iterate through linked list, using head node as reference node
	// if (matrix_A != NULL) {
	// 	printk("Not enough nodes for multi-lateration\n");
	// }
	printk("Building Matrix A\n");

	// check if linked list is not empty (head node is not none)
	struct active_ibeacon_node *ref;
	if (sys_dlist_is_empty(&active_ibeacons)) {
		printk("No ibeacon nodes added\n");
		return false;
	}
	ref = SYS_DLIST_PEEK_HEAD_CONTAINER(&active_ibeacons, ref, link);	// used as reference beacon in calcs

	struct active_ibeacon_node *node;	// iteration variable
	int index = 0;
	SYS_DLIST_FOR_EACH_CONTAINER(&active_ibeacons, node, link) {
		if (node == ref) {
			continue;	// don't include referece beacon in matrix
		}
		matrix_A[index][0] = 2.0f * (ref->metadata_entry->x - node->metadata_entry->x);
		matrix_A[index][1] = 2.0f * (ref->metadata_entry->y - node->metadata_entry->y);
		index++;
	}

    if (index == 0) {
        printk("Not enough ibeacon nodes to build matrix A.\n");
		return false;
    }

    matrix_A_rows = index;

	// debug matrix A
    for (int i = 0; i < matrix_A_rows; i++) {
        int a0_int = (int)matrix_A[i][0];
        int a0_frac = (int)((matrix_A[i][0] - a0_int) * 1000.0f);
        int a1_int = (int)matrix_A[i][1];
        int a1_frac = (int)((matrix_A[i][1] - a1_int) * 1000.0f);

        if (a0_frac < 0) a0_frac = -a0_frac;
        if (a1_frac < 0) a1_frac = -a1_frac;

        printk("A[%d] = [%d.%03d, %d.%03d]\n",
               i, a0_int, a0_frac, a1_int, a1_frac);
    }
    return true;
}

static int ibeacon_add(const struct shell *sh, size_t argc, char **argv) {
	// argument validation
	if (argc != 2) {
		shell_error(sh, "Usage: ibeacon add <A-M>");
		return -EINVAL;
	}

	if (strlen(argv[1]) != 1) {
		shell_error(sh, "Expected single-letter ibeacon ID");
		return -EINVAL;
	}

	char id = argv[1][0];

	if (id < 'A' || id > 'M') {
		shell_error(sh, "Invalid ibeacon ID: %c", id);
		return -EINVAL;
	}

	// map arg ascii val -> list index
	int index = id - 'A';

	if (sys_dnode_is_linked(&ibeacon_nodes[index].link)) {	// check if we have already added this node to list
		shell_warn(sh, "ibeacon %c already added", id);
	}


	sys_dlist_append(&active_ibeacons, &ibeacon_nodes[index].link);	// add node to back of linked list

	// rebuild matrix A
	build_matrix_A();

	shell_print(sh, "Added ibeacon %c", id);


	return 0;
}

static int ibeacon_remove(const struct shell *sh, size_t argc, char **argv) {
	// argument validation
	if (argc != 2) {
		shell_error(sh, "Usage: ibeacon add <A-M>");
		return -EINVAL;
	}

	if (strlen(argv[1]) != 1) {
		shell_error(sh, "Expected single-letter ibeacon ID");
		return -EINVAL;
	}

	char id = argv[1][0];

	if (id < 'A' || id > 'M') {
		shell_error(sh, "Invalid ibeacon ID: %c", id);
		return -EINVAL;
	}

	// map arg ascii val -> list index
	int index = id - 'A';

	// do removing ibeacon things
	if (sys_dnode_is_linked(&ibeacon_nodes[index].link)) {
    	sys_dlist_remove(&ibeacon_nodes[index].link);
		build_matrix_A();

		shell_print(sh, "Removed ibeacon %c", id);
	} else {
		shell_print(sh, "Could not find ibeacon: %c", id);
	}
	return 0;
}

static int ibeacon_view(const struct shell *sh, size_t argc, char **argv) {
	// argument validation
	if (argc != 2) {
		shell_error(sh, "Usage: ibeacon add <A-M>");
		return -EINVAL;
	}

	if (strlen(argv[1]) != 1) {
		shell_error(sh, "Expected single-letter ibeacon ID");
		return -EINVAL;
	}

	char id = argv[1][0];

	if (id < 'A' || id > 'M') {
		shell_error(sh, "Invalid ibeacon ID: %c", id);
		return -EINVAL;
	}

	// map arg ascii val -> list index
	int index = id - 'A';

	if (strncmp(argv[1], "-a", 2) == 0) {
		// view all nodes' details
			// call helper function (like the one will be made for below) for all nodes
		return 0;
	}

	// check if that node exists
	if (sys_dnode_is_linked(&ibeacon_nodes[index].link)) {
		shell_print(sh, "Viewing ibeacon node %c details:", id);

		// make this a helper function
		shell_print(sh, "BLE Name: %s", static_nodes[index].name);
		shell_print(sh, "BLE MAC address: %s", static_nodes[index].mac_addr);
		shell_print(sh, "BLE major number: %u", static_nodes[index].major);
		shell_print(sh, "BLE minor number: %u", static_nodes[index].minor);
		shell_print(sh, "Fixed x coordinate: %u", static_nodes[index].x);
		shell_print(sh, "Fixed y coordinate: %u", static_nodes[index].y);
		shell_print(sh, "Left neighbour BLE name: <left>");
		shell_print(sh, "Right neighbour BLE name: <right>");

	} else {
		shell_print(sh, "Could not find ibeacon: %c", id);
	}

	return 0;
}

// ibeacon shell commands
SHELL_STATIC_SUBCMD_SET_CREATE(ibeacon_cmds,
	SHELL_CMD_ARG(add, NULL, "add an ibeacon node", ibeacon_add, 2, 0),
	SHELL_CMD_ARG(remove, NULL, "remove an ibeacon node", ibeacon_remove, 2, 0),
	SHELL_CMD_ARG(view, NULL, "view an (or all) ibeacon node/s", ibeacon_view, 2, 0),
	SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(ibeacon, &ibeacon_cmds, "ibeacon commands", NULL);

/* ==========================================================================
 * Main
 * ========================================================================== */

int main(void)
{
	int err;

	err = bt_enable(NULL);
	if (err) {
		printk("Bluetooth init failed (err %d)\n", err);
		return err;
	}

	printk("Bluetooth initialised\n");

	start_scan();

	// initialise dlist and create statically stored nodes
	sys_dlist_init(&active_ibeacons);
	for (int i = 0; i < NUM_KNOWN_NODES; i++) {
		sys_dnode_init(&ibeacon_nodes[i].link);
		ibeacon_nodes[i].metadata_entry = &static_nodes[i];
	}
	return 0;
}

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