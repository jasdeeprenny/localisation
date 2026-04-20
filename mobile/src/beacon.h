#ifndef BEACON_H
#define BEACON_H

#include <zephyr/kernel.h>
#include <stdint.h>

struct beacon_data {
    bool accepted;
    uint16_t major;
    uint16_t minor;
    int8_t rssi;
    int8_t rssi_1m;
};

extern struct k_msgq beacon_msgq;

#endif