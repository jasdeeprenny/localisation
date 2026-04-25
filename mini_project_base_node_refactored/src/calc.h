#ifndef CALC_H
#define CALC_H

#include <zephyr/kernel.h>
#include <stdbool.h>
#include "common.h"
#include "kf2d.h"

void calc_kf2d_init(void);
void printk_float(const char *label, float val);

typedef struct {
    float x_est;
    float y_est;
    float z_est;
} laterationOut;

#endif