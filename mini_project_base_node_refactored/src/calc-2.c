#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/dlist.h>
#include <string.h>
#include <math.h>

#include "calc.h"
#include "common.h"
#include "kf2d.h"

#define RSSI_A_VAL              -54.0f
#define RSSI_N_VAL               1.6f
#define CALC_STACKSIZE           8192
#define CALC_PRIORITY            5
#define IBEACON_M_HEIGHT_DEL     1

// Grid constants
#define GRID_WIDTH_M             3.4f
#define GRID_HEIGHT_M            7.0f

// KF initial state
#define KF_START_X_M             0.3f
#define KF_START_Y_M             1.0f

// KF initial covariance
#define KF_P0_X_VAR              (0.10f * 0.10f)
#define KF_P0_Y_VAR              (0.10f * 0.10f)
#define KF_P0_VX_VAR             (1.00f * 1.00f)
#define KF_P0_VY_VAR             (1.00f * 1.00f)

#define MAX_USABLE_DIST          8.3f

// FIX: Reduced from 1.0 -> trusts motion model more, reduces jitter
#define KF_Q_ACCEL_VAR           0.3f

// FIX: Increased from 0.6 -> multilat is noisy, KF should trust it less
#define KF_R_X_VAR               (1.2f * 1.2f)
#define KF_R_Y_VAR               (1.2f * 1.2f)

#define KF_MIN_DT_S              0.02f
#define KF_MAX_DT_S              1.00f
#define KF_GRID_MARGIN_M         0.5f
#define KF_MAX_INNOVATION_M      2.0f

// FIX: RSSI smoothing - average last N readings per beacon before ranging
#define RSSI_AVG_WINDOW          5

extern sys_dlist_t active_ibeacons;
extern struct active_ibeacon_node ibeacon_nodes[NUM_KNOWN_NODES];

// Multilateration working matrices
static float matrix_A[NUM_KNOWN_NODES - 1][2];
static float vector_B[NUM_KNOWN_NODES - 1];
static float row_weights[NUM_KNOWN_NODES - 1];
static int   matrix_A_rows;

Kf2d kf2d;

// FIX: Per-node RSSI ring buffers (indexed by ibeacon_nodes slot index)
static int8_t rssi_history[NUM_KNOWN_NODES][RSSI_AVG_WINDOW];
static int    rssi_history_idx[NUM_KNOWN_NODES];
static int    rssi_history_count[NUM_KNOWN_NODES];


/* -----------------------------------------------------------------------
 * Helpers
 * --------------------------------------------------------------------- */

void printk_float(const char *label, float val)
{
    int neg = 0;
    if (val < 0.0f) { neg = 1; val = -val; }
    int whole = (int)val;
    int frac  = (int)((val - whole) * 1000.0f + 0.5f);
    if (frac >= 1000) { whole++; frac -= 1000; }
    if (neg) printk("%s = -%d.%03d\n", label, whole, frac);
    else     printk("%s = %d.%03d\n",  label, whole, frac);
}

void calc_kf2d_init(void)
{
    Kf2dConfig config = {
        .start_x_m        = KF_START_X_M,
        .start_y_m        = KF_START_Y_M,
        .p0_x_var         = KF_P0_X_VAR,
        .p0_y_var         = KF_P0_Y_VAR,
        .p0_vx_var        = KF_P0_VX_VAR,
        .p0_vy_var        = KF_P0_VY_VAR,
        .q_accel_var      = KF_Q_ACCEL_VAR,
        .r_x_var          = KF_R_X_VAR,
        .r_y_var          = KF_R_Y_VAR,
        .grid_width_m     = GRID_WIDTH_M,
        .grid_height_m    = GRID_HEIGHT_M,
        .grid_margin_m    = KF_GRID_MARGIN_M,
        .max_innovation_m = KF_MAX_INNOVATION_M,
    };
    kf2d_init(&kf2d, &config);
    printk_float("IN CALC kf->x[0] ", kf2d.x[0]);
}


/* -----------------------------------------------------------------------
 * RSSI smoothing
 * --------------------------------------------------------------------- */

/**
 * Push a new RSSI sample into the ring buffer for the given node slot,
 * then return the integer average across the window.
 */
static int8_t rssi_push_and_avg(int node_idx, int8_t new_rssi)
{
    rssi_history[node_idx][rssi_history_idx[node_idx]] = new_rssi;
    rssi_history_idx[node_idx] =
        (rssi_history_idx[node_idx] + 1) % RSSI_AVG_WINDOW;

    if (rssi_history_count[node_idx] < RSSI_AVG_WINDOW) {
        rssi_history_count[node_idx]++;
    }

    int32_t sum = 0;
    for (int j = 0; j < rssi_history_count[node_idx]; j++) {
        sum += rssi_history[node_idx][j];
    }
    return (int8_t)(sum / rssi_history_count[node_idx]);
}

/**
 * Convert smoothed RSSI -> distance for every active node.
 * Heights correction applied to the elevated 4011-M beacon.
 */
static void rssi_to_dist(const int8_t *rssi_array)
{
    k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);

    for (int i = 0; i < NUM_KNOWN_NODES; i++) {
        if (!sys_dnode_is_linked(&ibeacon_nodes[i].link)) continue;

        // FIX: smooth before ranging
        int8_t smoothed = rssi_push_and_avg(i, rssi_array[i]);

        ibeacon_nodes[i].rssi_dist = powf(10.0f,
            (RSSI_A_VAL - (float)smoothed) / (10.0f * RSSI_N_VAL));

        // Height correction for elevated beacon
        if (strncmp(ibeacon_nodes[i].metadata_entry->name, "4011-M", 6) == 0) {
            float d3   = ibeacon_nodes[i].rssi_dist;
            float h    = (float)IBEACON_M_HEIGHT_DEL;
            float d2sq = (d3 * d3) - (h * h);
            if (d2sq < 0.0f) d2sq = 0.0f;
            ibeacon_nodes[i].rssi_dist = sqrtf(d2sq);
        }
    }

    k_mutex_unlock(&ibeacon_state_mutex);
}


/* -----------------------------------------------------------------------
 * Multilateration system builder
 * --------------------------------------------------------------------- */

/**
 * FIX: Select the closest active node as reference beacon.
 * Strongest signal = most reliable range estimate.
 * Must be called with ibeacon_state_mutex held.
 */
static struct active_ibeacon_node *find_ref_node(void)
{
    struct active_ibeacon_node *ref  = NULL;
    struct active_ibeacon_node *node = NULL;

    SYS_DLIST_FOR_EACH_CONTAINER(&active_ibeacons, node, link) {
        if (ref == NULL || node->rssi_dist < ref->rssi_dist) {
            ref = node;
        }
    }
    return ref;
}

/**
 * FIX: Build matrix A, vector b, and weight vector in a single locked pass
 * so they all use the same reference beacon. Previously these were three
 * separate functions with separate mutex acquisitions, risking inconsistency.
 *
 * Returns false if there are insufficient active nodes.
 */
static bool build_system(void)
{
    k_mutex_lock(&ibeacon_state_mutex, K_FOREVER);

    if (sys_dlist_is_empty(&active_ibeacons)) {
        k_mutex_unlock(&ibeacon_state_mutex);
        return false;
    }

    struct active_ibeacon_node *ref = find_ref_node();
    if (ref == NULL) {
        k_mutex_unlock(&ibeacon_state_mutex);
        return false;
    }

    struct active_ibeacon_node *node;
    int index = 0;

    SYS_DLIST_FOR_EACH_CONTAINER(&active_ibeacons, node, link) {
        if (node == ref) continue;

        float xi = node->metadata_entry->x;
        float yi = node->metadata_entry->y;
        float xk = ref->metadata_entry->x;
        float yk = ref->metadata_entry->y;
        float ri = node->rssi_dist;
        float rk = ref->rssi_dist;

        // Matrix A row: 2*(xk - xi), 2*(yk - yi)
        matrix_A[index][0] = 2.0f * (xk - xi);
        matrix_A[index][1] = 2.0f * (yk - yi);

        // Vector b entry
        vector_B[index] = (ri * ri) - (rk * rk)
                        - (xi * xi) - (yi * yi)
                        + (xk * xk) + (yk * yk);

        // Weight: inverse square of distance; zero if beacon is too far
        row_weights[index] = (ri > MAX_USABLE_DIST) ? 0.0f : (1.0f / (ri * ri));

        index++;
    }

    k_mutex_unlock(&ibeacon_state_mutex);

    if (index == 0) return false;

    matrix_A_rows = index;
    return true;
}


/* -----------------------------------------------------------------------
 * Localisation (weighted least squares)
 * --------------------------------------------------------------------- */

/**
 * Weighted least-squares: x = (A^T W A)^-1 (A^T W b)
 *
 * FIX: send_location() removed from here — caller is responsible.
 * Returns {-1, -1} if the system is degenerate (singular AtA).
 */
static laterationOut estimate_location_ls(void)
{
    laterationOut out = {0};

    // --- A^T W A ---
    float AtA[2][2] = {0};
    for (int i = 0; i < matrix_A_rows; i++) {
        float w = row_weights[i];
        AtA[0][0] += w * matrix_A[i][0] * matrix_A[i][0];
        AtA[0][1] += w * matrix_A[i][0] * matrix_A[i][1];
        AtA[1][1] += w * matrix_A[i][1] * matrix_A[i][1];
    }
    AtA[1][0] = AtA[0][1];

    // --- Determinant / invertibility check ---
    float det = AtA[0][0] * AtA[1][1] - AtA[0][1] * AtA[1][0];
    if (fabsf(det) < 1e-6f) {
        printk("calc: AtA singular (det~0), skipping estimate\n");
        out.x_est = -1.0f;
        out.y_est = -1.0f;
        return out;
    }

    // --- (A^T W A)^-1 ---
    float invAtA[2][2];
    invAtA[0][0] =  AtA[1][1] / det;
    invAtA[0][1] = -AtA[0][1] / det;
    invAtA[1][0] = -AtA[1][0] / det;
    invAtA[1][1] =  AtA[0][0] / det;

    // --- A^T W b ---
    float Atb[2] = {0};
    for (int i = 0; i < matrix_A_rows; i++) {
        float w = row_weights[i];
        Atb[0] += w * matrix_A[i][0] * vector_B[i];
        Atb[1] += w * matrix_A[i][1] * vector_B[i];
    }

    // --- x = (A^T W A)^-1 (A^T W b) ---
    float x_est = invAtA[0][0] * Atb[0] + invAtA[0][1] * Atb[1];
    float y_est = invAtA[1][0] * Atb[0] + invAtA[1][1] * Atb[1];

    // Clamp to grid bounds
    x_est = (x_est < 0.0f) ? 0.0f : (x_est > GRID_WIDTH_M  ? GRID_WIDTH_M  : x_est);
    y_est = (y_est < 0.0f) ? 0.0f : (y_est > GRID_HEIGHT_M ? GRID_HEIGHT_M : y_est);

    out.x_est = x_est;
    out.y_est = y_est;
    out.z_est = 0;
    return out;
}


/* -----------------------------------------------------------------------
 * Location message dispatch
 * --------------------------------------------------------------------- */

static void send_location(float x_est, float y_est)
{
    struct location_data location = {
        .x_est     = (int)(x_est * 1000000),
        .y_est     = (int)(y_est * 1000000),
        .timestamp = k_uptime_get()
    };
    k_msgq_put(&location_msgq, &location, K_NO_WAIT);
}


/* -----------------------------------------------------------------------
 * Main calculation thread
 * --------------------------------------------------------------------- */

static void calc_thread(void)
{
    struct rssi_snapshot_msg msg;
    calc_kf2d_init();

    while (1) {
        if (k_msgq_get(&rssi_msgq, &msg, K_FOREVER) != 0) continue;

        // 1. Smooth RSSI and convert to distances
        rssi_to_dist(msg.rssi);

        // 2. Build A, b, W in a single consistent pass
        if (!build_system()) continue;

        // 3. Weighted least-squares multilateration
        laterationOut latLocation = estimate_location_ls();
        if (latLocation.x_est < 0.0f) continue;   // degenerate, skip

        // FIX: Feed multilat result into Kalman filter
        kf2dOut kfLocation = calc_kf2d_step(latLocation.x_est,
                                             latLocation.y_est,
                                             &kf2d);

        // FIX: Send KF-smoothed position, not raw multilat
        send_location(kfLocation.x_kal, kfLocation.y_kal);

        // Uncomment to compare raw vs filtered on terminal:
        // printk_float("Multilat x: ", latLocation.x_est);
        // printk_float("Multilat y: ", latLocation.y_est);
        // printk_float("Kalman   x: ", kfLocation.x_kal);
        // printk_float("Kalman   y: ", kfLocation.y_kal);
    }
}

K_THREAD_DEFINE(calc_thread_id, CALC_STACKSIZE, calc_thread, NULL, NULL, NULL,
        CALC_PRIORITY, 0, 0);
