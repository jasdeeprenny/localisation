/*
 * common.h
 * Shared configurations and structures across the Mobile Node.
 */
#ifndef COMMON_H
#define COMMON_H

#include <zephyr/kernel.h>
#include <stdint.h>

#define NUM_KNOWN_NODES 13
#define RSSI_NO_SIGNAL -128

/* Payload structure pushed to the message queue */
struct scan_payload {
    int8_t rssis[NUM_KNOWN_NODES];
};

/* Global message queue for passing RSSI arrays from scanner to NUS sender */
extern struct k_msgq rssi_msgq;

#endif /* COMMON_H */