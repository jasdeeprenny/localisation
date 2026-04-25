#ifndef KALMAN2D_H
#define KALMAN2D_H

#include <stdbool.h>
#include <stdint.h>

#define STATE_VECTOR_LEN   4

typedef struct {
    float start_x_m;
    float start_y_m;

    float p0_x_var;
    float p0_y_var;
    float p0_vx_var;
    float p0_vy_var;

    float q_accel_var;

    float r_x_var;
    float r_y_var;

    float grid_width_m;
    float grid_height_m;
    float grid_margin_m;

    float max_innovation_m;
} Kf2dConfig;

typedef struct {
    float x[STATE_VECTOR_LEN];          // [x, y, vx, vy]
    float P[STATE_VECTOR_LEN][STATE_VECTOR_LEN];       // state covariance matrix

    Kf2dConfig config;

    int64_t last_update_ms;
    bool has_last_update_time;
} Kf2d;

typedef struct {
    float x_kal;
    float y_kal;
} kf2dOut;

kf2dOut calc_kf2d_step(float x_est, float y_est, Kf2d *kf2d);
void kf2d_init(Kf2d *kf, const Kf2dConfig *config);

#endif