#ifndef CALC_H
#define CALC_H

#include <zephyr/kernel.h>
#include "main.h"
#include <stdbool.h>

bool build_matrix_A(void);

struct rssi_snapshot_msg {
	int8_t rssi[NUM_KNOWN_NODES];
};

extern struct k_msgq rssi_msgq;
#endif