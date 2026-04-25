#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/dlist.h>
#include <string.h>
#include <math.h>

#include "calc.h"
#include "common.h"

#define RSSI_A_VAL	-60.0f
#define RSSI_N_VAL	3.5f
#define CALC_STACKSIZE 2048
#define CALC_PRIORITY 5
#define IBEACON_M_HEIGHT_DEL 1

extern sys_dlist_t active_ibeacons;
extern struct active_ibeacon_node ibeacon_nodes[NUM_KNOWN_NODES];

// store global matrix A and vector b
static float matrix_A[NUM_KNOWN_NODES - 1][2];
static float vector_B[NUM_KNOWN_NODES - 1];
static float row_weights[NUM_KNOWN_NODES - 1];
static int matrix_A_rows;	// curr num of active/meaningful rows in A, b, and W to use

static void printk_float(const char *label, float val)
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

/**
 * helper function converting raw rssi values -> distance values
 * 
 * Core model: RSSI = A - 10*n*log10(d) + noise(scenario)
 * Inverse: d = 10 ** ((A - RSSI) / (10*n))
*/
static void rssi_to_dist(const int8_t *rssi_array) {
    k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);
	for (int i = 0; i < NUM_KNOWN_NODES; i++) {
		if (sys_dnode_is_linked(&ibeacon_nodes[i].link)) {
			ibeacon_nodes[i].rssi_dist = powf(10.0f, (RSSI_A_VAL - (float)rssi_array[i]) / (10.0f * RSSI_N_VAL));

		if (strncmp(ibeacon_nodes[i].metadata_entry->name, "4011-M", 6) == 0) {
			float d3 = ibeacon_nodes[i].rssi_dist;
			float h = IBEACON_M_HEIGHT_DEL;

			float d2_sq = (d3 * d3) - (h * h);		// compute 2d projection of d3
			if (d2_sq < 0.0f) {						// clamp if d3 < h
				d2_sq = 0.0f;
			}

			ibeacon_nodes[i].rssi_dist = sqrtf(d2_sq);
		}
		}
	}
    k_mutex_unlock(&ibeacon_state_mutex);
	return;
}

bool build_matrix_A(void) {
	// iterate through linked list, using head node as reference node
	// if (matrix_A != NULL) {
	// 	printk("Not enough nodes for multi-lateration\n");
	// }
	printk("Building Matrix A\n");
	// check if linked list is not empty (head node is not none)
	struct active_ibeacon_node *ref;

    k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);

	if (sys_dlist_is_empty(&active_ibeacons)) {
		printk("No ibeacon nodes added\n");
    	k_mutex_unlock(&ibeacon_state_mutex);
		return false;
	}
	ref = SYS_DLIST_PEEK_HEAD_CONTAINER(&active_ibeacons, ref, link);	// used as reference beacon in calcs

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
    
    k_mutex_unlock(&ibeacon_state_mutex);

    if (index == 0) {
        printk("Not enough ibeacon nodes to build matrix A.\n");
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

        printk("A[%d] = [%d.%03d, %d.%03d]\n",
               i, a0_int, a0_frac, a1_int, a1_frac);
    }
    return true;
}

static void build_vector_b(void) {

	// check if linked list is not empty (head node is not none)
	struct active_ibeacon_node *ref;

    k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);

	if (sys_dlist_is_empty(&active_ibeacons)) {
		printk("No ibeacon nodes added\n");
    	k_mutex_unlock(&ibeacon_state_mutex);
		return;
	}
	ref = SYS_DLIST_PEEK_HEAD_CONTAINER(&active_ibeacons, ref, link);	// used as reference beacon in calcs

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

    k_mutex_unlock(&ibeacon_state_mutex);

    if (index == 0) {
        printk("Not enough ibeacon nodes to build vector B.\n");
		return;
    }

    matrix_A_rows = index;
    return;
}

static void build_weights(void) {
	// check if linked list is not empty (head node is not none)
	struct active_ibeacon_node *ref;

    k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);

	if (sys_dlist_is_empty(&active_ibeacons)) {
		printk("No ibeacon nodes added\n");
    	k_mutex_unlock(&ibeacon_state_mutex);
		return;
	}
	ref = SYS_DLIST_PEEK_HEAD_CONTAINER(&active_ibeacons, ref, link);	// used as reference beacon in calcs

	struct active_ibeacon_node *node;	// iteration variable
	int index = 0;
	SYS_DLIST_FOR_EACH_CONTAINER(&active_ibeacons, node, link) {
		if (node == ref) {
			continue;	// don't include referece beacon in matrix
		}

		const float eps = 0.1f;
		float ri = node->rssi_dist;

		row_weights[index] = 1.0f / ((ri * ri) + eps);
		index++;
	}
    k_mutex_unlock(&ibeacon_state_mutex);
}

static void send_location(float x_est, float y_est, const int8_t *rssi_array) {

	static bool first = true;
    static float last_x = 0.0f;
    static float last_y = 0.0f;
    static int64_t start_time = 0;
    static float total_distance = 0.0f;

    int64_t now = k_uptime_get();

    if (first) {
        start_time = now;
        last_x = x_est;
        last_y = y_est;
        first = false;
    }

    float dx = x_est - last_x;
    float dy = y_est - last_y;
    float step = sqrtf(dx * dx + dy * dy);

    total_distance += step;

    float elapsed_s = (now - start_time) / 1000.0f;
    float avg_velocity = 0.0f;

    if (elapsed_s > 0.0f) {
        avg_velocity = total_distance / elapsed_s;
    }

    last_x = x_est;
    last_y = y_est;

	struct location_data location = {
        .x_est = (int) (last_x * 1000000),
        .y_est = (int) (last_y * 1000000),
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

static void estimate_location_ls(const int8_t *rssi_array) {
	// x = (A^T * A)^-1 * A^Tb

	// calculate A^T * A
	float matrix_AtA[2][2] = {0};
	for (int i = 0; i < matrix_A_rows; i++) {

		// --- UNWEIGHTED LATERATION ---
		// matrix_AtA[0][0] += matrix_A[i][0] * matrix_A[i][0];
		// matrix_AtA[0][1] += matrix_A[i][0] * matrix_A[i][1];
		// matrix_AtA[1][1] += matrix_A[i][1] * matrix_A[i][1];

		// --- WEIGHTED LATERATION ---
		printk("w[%u] ", i);
		printk_float("-->", row_weights[i]);
		matrix_AtA[0][0] += row_weights[i] * matrix_A[i][0] * matrix_A[i][0];
		matrix_AtA[0][1] += row_weights[i] * matrix_A[i][0] * matrix_A[i][1];
		matrix_AtA[1][1] += row_weights[i] * matrix_A[i][1] * matrix_A[i][1];

	}
	matrix_AtA[1][0] = matrix_AtA[0][1];

	// calculate determinant of 2x2 (ad - bc)
	float detAtA = (matrix_AtA[0][0] * matrix_AtA[1][1]) - (matrix_AtA[0][1] * matrix_AtA[1][0]);
	if (detAtA == 0) {
		printk("Matrix AtA is not invertible: det(AtA) = 0\n");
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
	
	// ===== DEBUG PRINT =====
	printk_float("==>LSE location estimate (x):", x_est);
	printk_float("==>LSE location estimate (y):", y_est);

	// Send location to usb comms thread
	send_location(x_est, y_est, rssi_array);
}

static void calc_thread(void) {
	struct rssi_snapshot_msg msg;

	while (1) {
		if (k_msgq_get(&rssi_msgq, &msg, K_FOREVER) == 0) {
			printk("Calc thread recieved RSSI snapshot\n");

			rssi_to_dist(msg.rssi);
			build_vector_b();
			build_weights();
			
			if (build_matrix_A() == true) {
				estimate_location_ls(msg.rssi);
			}
		}
	}
}

K_THREAD_DEFINE(calc_thread_id, CALC_STACKSIZE, calc_thread, NULL, NULL, NULL,
        CALC_PRIORITY, 0, 0);