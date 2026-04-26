#include "kf2d.h"
#include <string.h>
#include <math.h>
#include <zephyr/kernel.h>
#include "calc.h"

// void kf2d_predict(float x_est, float y_est, Kf2d *kf2d, float dt) {

// }

kf2dOut calc_kf2d_step(float x_est, float y_est, Kf2d *kf2d) {
    // printk_float("kf->config.start_x_m ", kf2d->config.start_x_m);
    // printk_float("IN FXN kf2d->x[0]", kf2d->x[0]);
    // printk("inside kf2d ptr = %p\n", kf2d);
    // printk_float("inside x0", kf2d->x[0]);



    int64_t curr_time = k_uptime_get();
    float dt;
    kf2dOut out;

    float F[STATE_VECTOR_LEN][STATE_VECTOR_LEN] = {0};
    float Ft[STATE_VECTOR_LEN][STATE_VECTOR_LEN] = {0};
    float Q[STATE_VECTOR_LEN][STATE_VECTOR_LEN] = {0};
    float FP[STATE_VECTOR_LEN][STATE_VECTOR_LEN] = {0};
    float P_pred[STATE_VECTOR_LEN][STATE_VECTOR_LEN] = {0};
    float measurement_err[2] = {0};
    float S[2][2] = {0};
    float K[STATE_VECTOR_LEN][2] = {0};


    // handle first step call
        //     set last_update_ms = now_ms
        // just return input
    if (kf2d->has_last_update_time == false) {
        kf2d->last_update_ms = curr_time;
        kf2d->has_last_update_time = true;

        out.x_kal = x_est;
        out.y_kal = y_est;

        kf2d->x[2] = 0.0f;
        kf2d->x[3] = 0.0f;

        out.x_kal = kf2d->x[0];
        out.y_kal = kf2d->x[1];

        // printk_float("First step x: ", out.x_kal);
        // printk_float("First step y: ", out.y_kal);

        return out;
    }

    dt = (curr_time - kf2d->last_update_ms) / 1000.0f;  // convert to seconds for calcs
    kf2d->last_update_ms = curr_time;
    // printk_float("dt: ", dt);

    // build F (maybe do this in init? don't want to do this every step)
    F[0][0] = 1.0f;
    F[0][2] = dt;

    F[1][1] = 1.0f;
    F[1][3] = dt;

    F[2][2] = 1.0f;
    F[3][3] = 1.0f;

    // build Q
    float q = kf2d->config.q_accel_var;

    float dt2 = dt * dt;
    float dt3 = dt2 * dt;
    float dt4 = dt2 * dt2;

    Q[0][0] = q * dt4 / 4.0f;
    Q[0][2] = q * dt3 / 2.0f;

    Q[1][1] = q * dt4 / 4.0f;
    Q[1][3] = q * dt3 / 2.0f;

    Q[2][0] = q * dt3 / 2.0f;
    Q[2][2] = q * dt2;

    Q[3][1] = q * dt3 / 2.0f;
    Q[3][3] = q * dt2;

    // --- Prediction Step --- (make helper?)
    // x_pred = x_prev + vx*dt
    // y_pred = y_prev + vy*dt
    // vx_pred = vx_prev (constant velocity model)
    // vy_pred = vy_prev (constant velocity model)
    // kf2d->x[0] = kf2d->config.start_x_m;
    // printk_float("set kf2d->x[0]: ", kf2d->x[0]);

    float x_pred = kf2d->x[0] + (kf2d->x[2] * dt);
    float y_pred = kf2d->x[1] + (kf2d->x[3] * dt);
    float vx_pred = kf2d->x[2];
    float vy_pred = kf2d->x[3];

    // update current state to hold predicted vals
    kf2d->x[0] = x_pred;
    kf2d->x[1] = y_pred;
    kf2d->x[2] = vx_pred;
    kf2d->x[3] = vy_pred;
    // printk_float("x_pred: ", kf2d->x[0]);
    // printk_float("y_pred: ", kf2d->x[1]);
    // printk_float("vx_pred: ", kf2d->x[2]);
    // printk_float("vy_pred: ", kf2d->x[3]);


    // reduce redundant iteration below?

    // build Ft
    for (int i = 0; i < STATE_VECTOR_LEN; i++) {
        for (int j = 0; j < STATE_VECTOR_LEN; j++) {
            Ft[i][j] = F[j][i];
        }
    }

    // compute FP
    for (int i = 0; i < STATE_VECTOR_LEN; i++) {
        for (int j = 0; j < STATE_VECTOR_LEN; j++) {
            FP[i][j] = 0.0f;

            for (int k = 0; k < 4; k++) {
                FP[i][j] += F[i][k] * kf2d->P[k][j];
            }
        }
    }

    // compute P_pred
    for (int i = 0; i < STATE_VECTOR_LEN; i++) {
        for (int j = 0; j < STATE_VECTOR_LEN; j++) {
            P_pred[i][j] = 0.0f;

            for (int k = 0; k < 4; k++) {
                P_pred[i][j] += FP[i][k] * Ft[k][j];
            }

            P_pred[i][j] += Q[i][j];
        }
    }

    // store P_pred in kf2d obj
    for (int i = 0; i < STATE_VECTOR_LEN; i++) {
        for (int j = 0; j < STATE_VECTOR_LEN; j++) {
            kf2d->P[i][j] = P_pred[i][j];
        }
    }

    // ALTERNATE MATHS WAY OF P_pred (later)
    // for (int i = 0; i < STATE_VECTOR_LEN; i++) {
    //     for (int j = 0; j < STATE_VECTOR_LEN; j++) {
    //         ;
    //     }
    // }

    // --- Measurement Step ---
    // measurement_err = measurement - prediction
    measurement_err[0] = x_est - x_pred;
    measurement_err[1] = y_est - y_pred;

    // build S matrix
    S[0][0] = kf2d->P[0][0] + kf2d->config.r_x_var;
    S[0][1] = kf2d->P[0][1];
    S[1][0] = kf2d->P[1][0];
    S[1][1] = kf2d->P[1][1] + kf2d->config.r_y_var;

    // printk("S matrix:\n");
    // printk_float("S[0][0]", S[0][0]);
    // printk_float("S[0][1]", S[0][1]);
    // printk_float("S[1][0]", S[1][0]);
    // printk_float("S[1][1]", S[1][1]);

    // build S^-1
    float detS = S[0][0] * S[1][1] - S[0][1] * S[1][0];

    if (detS == 0) {
        printk("Cannot invert S\n");
        return out;    // handle this
    }

    float invS00 =  S[1][1] / detS;
    float invS01 = -S[0][1] / detS;
    float invS10 = -S[1][0] / detS;
    float invS11 =  S[0][0] / detS;

    // build K
    for (int i = 0; i < STATE_VECTOR_LEN; i++) {
        float Pi0 = kf2d->P[i][0];
        float Pi1 = kf2d->P[i][1];

        K[i][0] = Pi0 * invS00 + Pi1 * invS10;
        K[i][1] = Pi0 * invS01 + Pi1 * invS11;
    }

    // --- Update States --- ##########
    // update next state
    for (int i = 0; i < STATE_VECTOR_LEN; i++) {
        kf2d->x[i] += K[i][0] * measurement_err[0]
                + K[i][1] * measurement_err[1];
    }

    float innovation_dist = sqrtf(
        measurement_err[0] * measurement_err[0] +
        measurement_err[1] * measurement_err[1]
    );

    if (innovation_dist > kf2d->config.max_innovation_m) {
        // printk("KF rejected measurement: innovation too large\n");
        // printk_float("innovation_dist", innovation_dist);

        out.x_kal = kf2d->x[0];   // predicted x
        out.y_kal = kf2d->x[1];   // predicted y

        return out;
    }

    // update covariance P = (1 - KH)P_pred
    float P_pred_copy[STATE_VECTOR_LEN][STATE_VECTOR_LEN] = {0};
    float P_updated[STATE_VECTOR_LEN][STATE_VECTOR_LEN] = {0};

    for (int i = 0; i < STATE_VECTOR_LEN; i++) {
        for (int j = 0; j < STATE_VECTOR_LEN; j++) {
            P_pred_copy[i][j] = kf2d->P[i][j];
        }
    }

    for (int i = 0; i < STATE_VECTOR_LEN; i++) {
        for (int j = 0; j < STATE_VECTOR_LEN; j++) {
            P_updated[i][j] = P_pred_copy[i][j]
                            - K[i][0] * P_pred_copy[0][j]
                            - K[i][1] * P_pred_copy[1][j];
        }
    }

    for (int i = 0; i < STATE_VECTOR_LEN; i++) {
        for (int j = 0; j < STATE_VECTOR_LEN; j++) {
            kf2d->P[i][j] = P_updated[i][j];
        }
    }


    out.x_kal = kf2d->x[0];
    out.y_kal = kf2d->x[1];
    // add velocity information?
    return out;
}

void kf2d_init(Kf2d *kf, Kf2dConfig *config)
{
    if (kf == NULL || config == NULL) {
        return;
    }

    memset(kf, 0, sizeof(*kf));

    kf->config = *config;

    // Initial state:
    // x = start_x
    // y = start_y
    // vx = 0
    // vy = 0
    // printk("KFD2 INIT\n");
    kf->x[0] = kf->config.start_x_m;       
    kf->x[1] = kf->config.start_y_m;        
    kf->x[2] = 0.0f;    // initial vx = 0
    kf->x[3] = 0.0f;    // initial vy = 0
    // printk_float("IN INIT kf->x[0] ", kf->x[0]);


    // Initial covariance matrix P
    kf->P[0][0] = kf->config.p0_x_var;
    kf->P[1][1] = kf->config.p0_y_var;
    kf->P[2][2] = kf->config.p0_vx_var;
    kf->P[3][3] = kf->config.p0_vy_var;

    // Timing is not initialised here.
    // First kf2d_step() call should set last_update_ms using current timestamp.
    kf->last_update_ms = 0;
    kf->has_last_update_time = false;
}