#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/dlist.h>
#include <string.h>
#include <math.h>

#include "calc.h"
#include "common.h"
#include "kf2d.h"

#define RSSI_A_VAL	-54.0f
#define RSSI_N_VAL	1.6f
#define CALC_STACKSIZE 8192
#define CALC_PRIORITY 5
#define IBEACON_M_HEIGHT_DEL 1

// constants used to configure kf2d lib
#define GRID_WIDTH_M                 3.4f
#define GRID_HEIGHT_M                8.3f

// starting position
#define KF_START_X_M                 0.3f
#define KF_START_Y_M                 1.0f

// uncertainty about startup x, y, vx, vy (variance)
#define KF_P0_X_VAR                  (0.10f * 0.10f)
#define KF_P0_Y_VAR                  (0.10f * 0.10f)
#define KF_P0_VX_VAR                 (1.00f * 1.00f)
#define KF_P0_VY_VAR                 (1.00f * 1.00f)

#define MAX_USABLE_DIST				12.0f

// Tune
// Larger = faster response, more jitter.
// Smaller = smoother, more lag.
#define KF_Q_ACCEL_VAR               1.0f

// measurement position variance
#define KF_R_X_VAR                   (0.1f * 0.1f)
#define KF_R_Y_VAR                   (0.1f * 0.1f)

// bound dt for safety (not tuning)
#define KF_MIN_DT_S                  0.02f
#define KF_MAX_DT_S                  1.00f

#define KF_GRID_MARGIN_M             0.5f	// allow measurements outside grid with margin
#define KF_MAX_INNOVATION_M          100.0f	// innovation = measurement - prediction

#define MIN_USABLE_DIST 			0.15f

#define RSSI_ALPHA 					0.15f
#define MIN_RSSI_DBM    			-85		// 85
#define MAX_RSSI_DBM    			-30		// 30


extern sys_dlist_t active_ibeacons;
extern struct active_ibeacon_node ibeacon_nodes[NUM_KNOWN_NODES];

// store global matrix A and vector b
static float matrix_A[NUM_KNOWN_NODES - 1][2];
static float vector_B[NUM_KNOWN_NODES - 1];
static float row_weights[NUM_KNOWN_NODES - 1];
static int matrix_A_rows;	// curr num of active/meaningful rows in A, b, and W to use
Kf2d kf2d;

/**
 * Helper function to debug floats on terminal.
*/
void printk_float(const char *label, float val)
{
    if (val < 0.0f) {
        val = -val;

        int whole = (int)val;
        int frac = (int)((val - whole) * 1000.0f + 0.5f);

        if (frac >= 1000) {
            whole += 1;
            frac -= 1000;
        }

        printk("%s = -%d.%03d\n", label, whole, frac);
    } else {
        int whole = (int)val;
        int frac = (int)((val - whole) * 1000.0f + 0.5f);

        if (frac >= 1000) {
            whole += 1;
            frac -= 1000;
        }

        printk("%s = %d.%03d\n", label, whole, frac);
    }
}

void calc_kf2d_init(void) {
	Kf2dConfig config = {
		.start_x_m = KF_START_X_M,
		.start_y_m = KF_START_Y_M,

		.p0_x_var = KF_P0_X_VAR,
		.p0_y_var = KF_P0_Y_VAR,
		.p0_vx_var = KF_P0_VX_VAR,
		.p0_vy_var = KF_P0_VY_VAR,

		.q_accel_var = KF_Q_ACCEL_VAR,

		.r_x_var = KF_R_X_VAR,
		.r_y_var = KF_R_Y_VAR,

		.grid_width_m = GRID_WIDTH_M,
		.grid_height_m = GRID_HEIGHT_M,
		.grid_margin_m = KF_GRID_MARGIN_M,

		.max_innovation_m = KF_MAX_INNOVATION_M,
	};

	// while (1) {
	// 	kf2d_init(&kf2d, &config);
	// 	printk_float("IN CALC kf->x[0] ", kf2d.x[0]);
	// }
		kf2d_init(&kf2d, &config);
		// printk_float("IN CALC kf->x[0] ", kf2d.x[0]);



}

/**
 * helper function converting raw rssi values -> distance values
 * 
 * Core model: RSSI = A - 10*n*log10(d) + noise(scenario)
 * Inverse: d = 10 ** ((A - RSSI) / (10*n))
*/
static void rssi_to_dist(const int8_t *rssi_array)
{
    for (int i = 0; i < NUM_KNOWN_NODES; i++) {
        if (!sys_dnode_is_linked(&ibeacon_nodes[i].link)) {
            continue;
        }
		if (ibeacon_nodes[i].metadata_entry == NULL) {
            printk("ibeacon_nodes[%d] metadata_entry is NULL\n", i);
            continue;
        }

        int8_t raw_rssi = rssi_array[i];
		
		//printk("Processing %s\n", ibeacon_nodes[i].metadata_entry->name);

        /*
         * Treat missing / invalid RSSI as unusable.
         * A large distance should later produce weight = 0.
         */
        if (raw_rssi == 0 ||
            raw_rssi < MIN_RSSI_DBM ||
            raw_rssi > MAX_RSSI_DBM) {

            ibeacon_nodes[i].rssi_dist = 100.0f;
            continue;
        }

        /*
         * RSSI filtering should happen before RSSI-to-distance conversion.
         */
        if (!ibeacon_nodes[i].rssi_filter_init) {
            ibeacon_nodes[i].filtered_rssi = (float)raw_rssi;
            ibeacon_nodes[i].rssi_filter_init = true;
        } else {
            ibeacon_nodes[i].filtered_rssi =
                RSSI_ALPHA * (float)raw_rssi +
                (1.0f - RSSI_ALPHA) * ibeacon_nodes[i].filtered_rssi;
        }

        /*
         * Convert filtered RSSI to distance.
         * This is the 3D distance estimate from beacon to mobile node.
         */
        float dist = powf(
            10.0f,
            (RSSI_A_VAL - ibeacon_nodes[i].filtered_rssi) /
            (10.0f * RSSI_N_VAL)
        );

        /*
         * If this is beacon M, project the 3D distance into the 2D plane.
         *
         * d3^2 = d2^2 + h^2
         * d2   = sqrt(d3^2 - h^2)
         */
        if (strncmp(ibeacon_nodes[i].metadata_entry->name, "4011-M", 6) == 0) {
            float h = IBEACON_M_HEIGHT_DEL;
            float d2_sq = (dist * dist) - (h * h);

            if (d2_sq < 0.0f) {
                d2_sq = 0.0f;
            }

            dist = sqrtf(d2_sq);
        }

        ibeacon_nodes[i].rssi_dist = dist;

        // printk("[%s] raw=%d filtered=", ibeacon_nodes[i].metadata_entry->name, raw_rssi);
        // printk_float("", ibeacon_nodes[i].filtered_rssi);
        // printk(" dist=");
        // printk_float("", ibeacon_nodes[i].rssi_dist);
        
    }
}

bool build_matrix_A(struct active_ibeacon_node *ref_beacon) {

    if (ref_beacon == NULL) {
        return false;
    }

	struct active_ibeacon_node *ref;

    // k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);

	if (sys_dlist_is_empty(&active_ibeacons)) {
		// printk("No ibeacon nodes added\n");
    	// k_mutex_unlock(&ibeacon_state_mutex);
		return false;
	}
	// ref = SYS_DLIST_PEEK_HEAD_CONTAINER(&active_ibeacons, ref, link);	// used as reference beacon in calcs
	ref = ref_beacon;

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
    
    // k_mutex_unlock(&ibeacon_state_mutex);

    if (index < 2) {
        // printk("Not enough ibeacon nodes to build matrix A.\n");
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

        // printk("A[%d] = [%d.%03d, %d.%03d]\n",
        //        i, a0_int, a0_frac, a1_int, a1_frac);
    }
    return true;
}

static void build_vector_b(struct active_ibeacon_node *ref_beacon) {

    if (ref_beacon == NULL) {
        return;
    }

	// check if linked list is not empty (head node is not none)
	struct active_ibeacon_node *ref;

    // k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);

	if (sys_dlist_is_empty(&active_ibeacons)) {
		// printk("No ibeacon nodes added\n");
    	// k_mutex_unlock(&ibeacon_state_mutex);
		return;
	}
	// ref = SYS_DLIST_PEEK_HEAD_CONTAINER(&active_ibeacons, ref, link);	// used as reference beacon in calcs
	ref = ref_beacon;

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

		// vector_B[index] =
		// 	(ri * ri)
		// 	- (rk * rk)
		// 	- (xi * xi)
		// 	- (yi * yi)
		// 	+ (xk * xk)
		// 	+ (yk * yk);

		float ri2 = ri * ri;
		float rk2 = rk * rk;
		float xi2 = xi * xi;
		float yi2 = yi * yi;
		float xk2 = xk * xk;
		float yk2 = yk * yk;

		float b_calc = ri2 - rk2 - xi2 - yi2 + xk2 + yk2;

		// if (index == 0) {
		// 	printk_float("ri2", ri2);
		// 	printk_float("rk2", rk2);
		// 	printk_float("xi2", xi2);
		// 	printk_float("yi2", yi2);
		// 	printk_float("xk2", xk2);
		// 	printk_float("yk2", yk2);
		// 	printk_float("b_calc", b_calc);
		// }

		vector_B[index] = b_calc;
		index++;
	}

    // k_mutex_unlock(&ibeacon_state_mutex);

    if (index < 2) {
        // printk("Not enough ibeacon nodes to build vector B.\n");
		matrix_A_rows = 0;
		return;
    }

    matrix_A_rows = index;
    return;
}

static void build_weights(struct active_ibeacon_node *ref_beacon) {
    if (ref_beacon == NULL) {
        return;
    }

	// check if linked list is not empty (head node is not none)
	struct active_ibeacon_node *ref;

    // k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);

	if (sys_dlist_is_empty(&active_ibeacons)) {
		// printk("No ibeacon nodes added\n");
    	// k_mutex_unlock(&ibeacon_state_mutex);
		return;
	}
	// ref = SYS_DLIST_PEEK_HEAD_CONTAINER(&active_ibeacons, ref, link);	// used as reference beacon in calcs
	ref = ref_beacon;
	struct active_ibeacon_node *node;	// iteration variable
	int index = 0;
	memset(row_weights, 0, sizeof(row_weights));

	SYS_DLIST_FOR_EACH_CONTAINER(&active_ibeacons, node, link) {
		if (node == ref) {
			continue;	// don't include referece beacon in matrix
		}

		float ri = node->rssi_dist;

		if (!isfinite(ri) || ri <= 0.0f || ri > MAX_USABLE_DIST) {
			row_weights[index] = 0.0f;
		} else {
			// if (ri < MIN_USABLE_DIST) {
			// 	ri = MIN_USABLE_DIST;
			// }

			row_weights[index] = 1.0f / (ri * ri);
			// printk("weight[%i]: ", index);
			// printk_float("", row_weights[index]);
		}
		index++;
	}
    // k_mutex_unlock(&ibeacon_state_mutex);
}

static void send_location(float x_est, float y_est, float x_kal, float y_kal, const int8_t *rssi_array) {

	static bool first = true;
    static float last_x = 0.0f;
    static float last_y = 0.0f;
    static int64_t start_time = 0;
    static float total_distance = 0.0f;

    int64_t now = k_uptime_get();

    if (first) {
        start_time = now;
        last_x = x_kal;
        last_y = y_kal;
        first = false;
    }

    float dx = x_kal - last_x;
    float dy = y_kal - last_y;
    float step = sqrtf(dx * dx + dy * dy);

    total_distance += step;

    float elapsed_s = (now - start_time) / 1000.0f;
    float avg_velocity = 0.0f;

    if (elapsed_s > 0.0f) {
        avg_velocity = total_distance / elapsed_s;
    }

    last_x = x_kal;
    last_y = y_kal;

	struct location_data location = {
        .x_est = (int) (x_est * 1000000),
        .y_est = (int) (y_est * 1000000),
		.x_kal = (int) (last_x * 1000000),
		.y_kal = (int) (last_y * 1000000),
        .timestamp = k_uptime_get(),
		.avg_velocity = (int) (avg_velocity * 1000000),
		.total_distance = (int) (total_distance * 1000000),
		.beacons_len = NUM_KNOWN_NODES
    };

	for (int i = 0; i < NUM_KNOWN_NODES; i++) {
		location.beacons[i].name = static_nodes[i].name;
		location.beacons[i].rssi = rssi_array[i];
	}

	k_msgq_put(&location_msgq, &location, K_NO_WAIT);
}

static laterationOut estimate_location_ls(const int8_t *rssi_array) {
	// x = (A^T * A)^-1 * A^Tb
	laterationOut out;

	// calculate A^T * A
	float matrix_AtA[2][2] = {0};
	for (int i = 0; i < matrix_A_rows; i++) {

		// --- UNWEIGHTED LATERATION ---
		// matrix_AtA[0][0] += matrix_A[i][0] * matrix_A[i][0];
		// matrix_AtA[0][1] += matrix_A[i][0] * matrix_A[i][1];
		// matrix_AtA[1][1] += matrix_A[i][1] * matrix_A[i][1];

		// --- WEIGHTED LATERATION ---
		// printk("w[%u] ", i);
		// printk_float("-->", row_weights[i]);
		matrix_AtA[0][0] += row_weights[i] * matrix_A[i][0] * matrix_A[i][0];
		matrix_AtA[0][1] += row_weights[i] * matrix_A[i][0] * matrix_A[i][1];
		matrix_AtA[1][1] += row_weights[i] * matrix_A[i][1] * matrix_A[i][1];

	}
	matrix_AtA[1][0] = matrix_AtA[0][1];

	// calculate determinant of 2x2 (ad - bc)
	float detAtA = (matrix_AtA[0][0] * matrix_AtA[1][1]) - (matrix_AtA[0][1] * matrix_AtA[1][0]);
	if (detAtA == 0) {
		printk("Matrix AtA is not invertible: det(AtA) = 0\n");
		return out;	// how to do this neater?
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
		// --- UNWEIGHTED LATERATION ---
        // vector_Atb[0] += matrix_A[i][0] * vector_B[i];
        // vector_Atb[1] += matrix_A[i][1] * vector_B[i];

		// --- WEIGHTED LATERATION ---
        vector_Atb[0] += row_weights[i] * matrix_A[i][0] * vector_B[i];
        vector_Atb[1] += row_weights[i] * matrix_A[i][1] * vector_B[i];
    }

    // calculate x = (A^T A)^-1 * (A^T b)
    float x_est = (matrix_invAtA[0][0] * vector_Atb[0]) +
             (matrix_invAtA[0][1] * vector_Atb[1]);

    float y_est = (matrix_invAtA[1][0] * vector_Atb[0]) +
             (matrix_invAtA[1][1] * vector_Atb[1]);
	

	// clamp localisation
	if (x_est > 3.4f) {
		x_est = 3.4f;
	} else if (x_est < 0.0f) {
		x_est = 0.0f;
	}

	if (y_est > 8.3f) {
		y_est = 8.3f;
	} else if (y_est < 0.0f) {
		y_est = 0.0f;
	}

	out.x_est = x_est;
	out.y_est = y_est;
	out.z_est = 0;
	
	// ===== DEBUG PRINT =====
	printk_float("==>LSE location estimate (x):", x_est);
	printk_float("==>LSE location estimate (y):", y_est);

	// Send location to usb comms thread (THIS SHOULD NOT BE HERE AND CALLED AFTER KF2D)

	return out;
}

/**
 * Returns reference beacon node for linearised lateration.
 * Chooses closest reference beacon (smallest .rssi_dist)
*/
static struct active_ibeacon_node* choose_reference_beacon(void) {
    struct active_ibeacon_node *node;
    struct active_ibeacon_node *best = NULL;

	// k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);

    SYS_DLIST_FOR_EACH_CONTAINER(&active_ibeacons, node, link) {
        // if (!node->valid) {
        //     continue;
        // }

        if ((node->rssi_dist <= 0.0f) || (node->rssi_dist > MAX_USABLE_DIST)) {
            continue;
        }

        if (best == NULL || node->rssi_dist < best->rssi_dist) {
            best = node;
        }
    }
    // k_mutex_unlock(&ibeacon_state_mutex);

    return best;
}

static bool localise_mode_enabled(void)
{
    if (k_sem_take(&localise_mode_sem, K_NO_WAIT) == 0) {
        k_sem_give(&localise_mode_sem);
        return true;
    }

    return false;
}

static void calc_thread(void)
{
    struct rssi_snapshot_msg msg;
    calc_kf2d_init();

    struct active_ibeacon_node *ref_beacon;

    while (1) {

        /*
         * Wait here until shell command:
         * base localise
         * gives localise_mode_sem.
         */
        k_sem_take(&localise_mode_sem, K_FOREVER);

        /*
         * Put it back so the semaphore acts like a mode flag.
         * base idle / base sniff can take it away to stop calc.
         */
        k_sem_give(&localise_mode_sem);

        while (localise_mode_enabled()) {

            if (k_msgq_get(&rssi_msgq, &msg, K_MSEC(200)) != 0) {
                continue;
            }

            laterationOut latLocation;
            kf2dOut kfLocation;

            k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);

            rssi_to_dist(msg.rssi);
            ref_beacon = choose_reference_beacon();

            if (ref_beacon != NULL) {
                build_vector_b(ref_beacon);
                build_weights(ref_beacon);

                if (build_matrix_A(ref_beacon) == true) {
                    latLocation = estimate_location_ls(msg.rssi);

                    kfLocation = calc_kf2d_step(
						latLocation.x_est,
						latLocation.y_est,
						&kf2d
					);

					printk_float("==>KF location estimate (x):", kfLocation.x_kal);
					printk_float("==>KF location estimate (y):", kfLocation.x_kal);

                    send_location(latLocation.x_est, latLocation.y_est, kfLocation.x_kal, kfLocation.y_kal, msg.rssi);

                }
            }

            k_mutex_unlock(&ibeacon_state_mutex);
        }
    }
}

K_THREAD_DEFINE(calc_thread_id, CALC_STACKSIZE, calc_thread, NULL, NULL, NULL,
        CALC_PRIORITY, 0, 0);