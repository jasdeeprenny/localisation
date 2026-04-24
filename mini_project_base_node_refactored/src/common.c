#include "common.h"

const struct static_node static_nodes[NUM_KNOWN_NODES] = {
    {"4011-A", "F5:75:FE:85:34:67", 2753,  32998, 0.0f, 0.0f, NULL, "4011-B"},
    {"4011-B", "E5:73:87:06:1E:86", 32975, 20959, 1.57f, 0.0f, "4011-A", "4011-C"},
    {"4011-C", "CA:99:9E:FD:98:B1", 26679, 40363, 3.17f, 0.0f, "4011-B", NULL},
    {"4011-D", "CB:1B:89:82:FF:FE", 41747, 38800, 3.17f, 2.03f, "4011-L", NULL},
    {"4011-E", "D4:D2:A0:A4:5C:AC", 30679, 51963, 3.17f, 4.46f, "4011-M", NULL},
    {"4011-F", "C1:13:27:E9:B7:7C", 6195,  18394, 3.17f, 6.68f, "4011-J", NULL},
    {"4011-G", "F1:04:48:06:39:A0", 30525, 30544, 3.17f, 8.53f, "4011-H", NULL},
    {"4011-H", "CA:0C:E0:DB:CE:60", 57395, 28931, 1.52f, 8.53f, "4011-I", "4011-G"},
    {"4011-I", "D4:7F:D4:7C:20:13", 60345, 49995, 0.0f, 8.53f, NULL, "4011-H"},
    {"4011-J", "F7:0B:21:F1:C8:E1", 12249, 30916, 0.0f, 6.73f, NULL, "4011-F"},
    {"4011-K", "FD:E0:8D:FA:3E:4A", 36748, 11457, 0.0f, 4.54f, NULL, "4011-M"},
    {"4011-L", "EE:32:F7:28:FA:AC", 27564, 27589, 0.0f, 2.04f, NULL, "4011-D"},
    {"4011-M", "F7:3B:46:A8:D7:2C", 49247, 52925, 1.57f, 4.54f, "4011-K", "4011-E"}
};

sys_dlist_t active_ibeacons;
struct active_ibeacon_node ibeacon_nodes[NUM_KNOWN_NODES];

K_MUTEX_DEFINE(ibeacon_state_mutex);

K_MSGQ_DEFINE(
    rssi_msgq,
    sizeof(struct rssi_snapshot_msg),
    4,  // queue depth
    4   // alignment 
);

K_MSGQ_DEFINE(
    location_msgq, 
    sizeof(struct location_data), 
    10, 
    4
);

K_SEM_DEFINE(sniffer_mode_sem, 0, 1);
K_SEM_DEFINE(localise_mode_sem, 0, 1);