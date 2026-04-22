#ifndef MAIN_H
#define MAIN_H

#include <zephyr/sys/dlist.h>
#include <stdint.h>

#define NUM_KNOWN_NODES 13
#define RSSI_NO_SIGNAL  -128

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
};

extern sys_dlist_t active_ibeacons;
extern struct active_ibeacon_node ibeacon_nodes[NUM_KNOWN_NODES];
extern const struct static_node static_nodes[NUM_KNOWN_NODES];
extern struct k_mutex ibeacon_state_mutex;
#endif