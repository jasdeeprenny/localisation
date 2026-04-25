#ifndef COMMON_H
#define COMMON_H

#include <zephyr/kernel.h>
#include <zephyr/sys/dlist.h>
#include <stdint.h>

#define NUM_KNOWN_NODES 13
#define PACKET_ID_LEN   7

#define PACKET_TOTAL_LEN (PACKET_ID_LEN + NUM_KNOWN_NODES)
#define MN_RSSI_ID      "JKSRSSI"

struct static_node {
    const char *name;
    const char *mac_addr;
    uint16_t major;
    uint16_t minor;
    float x;
    float y;
    const char *left_neighbour;
    const char *right_neighbour;
};

struct active_ibeacon_node {
    sys_dnode_t link;
    const struct static_node *metadata_entry;
    float rssi_dist;
    bool rssi_filter_init;
    float filtered_rssi;
};

struct rssi_snapshot_msg {
    int8_t rssi[NUM_KNOWN_NODES];
};

struct beacon_rssi_data {
    const char *name;
    int rssi;
};

struct location_data {
    int x_est;
    int y_est;
    int x_kal;
    int y_kal;
    int64_t timestamp;
    int avg_velocity;
    int total_distance;
    struct beacon_rssi_data beacons[NUM_KNOWN_NODES];
    size_t beacons_len;
};

struct sniffer_data {
    const char *type;
    const char *name;
    const char *mac_addr;
    uint16_t major;
    uint16_t minor;
    int rssi;
    int64_t timestamp;
};

/* Global Variables & IPC */
extern const struct static_node static_nodes[NUM_KNOWN_NODES];
extern sys_dlist_t active_ibeacons;
extern struct active_ibeacon_node ibeacon_nodes[NUM_KNOWN_NODES];
extern struct k_mutex ibeacon_state_mutex;
extern struct k_msgq rssi_msgq;
extern struct k_msgq location_msgq;
extern struct k_msgq sniffer_msgq;

/* ==========================================================================
 * Semaphore Declarations
 * ========================================================================== */
extern struct k_sem sniffer_mode_sem;
extern struct k_sem localise_mode_sem;

#endif /* COMMON_H */