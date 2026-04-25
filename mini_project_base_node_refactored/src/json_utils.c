#include "json_utils.h"
#include <zephyr/data/json.h>

static const struct json_obj_descr beacon_descr[] = {
    JSON_OBJ_DESCR_PRIM(struct beacon_rssi_data, name, JSON_TOK_STRING),
    JSON_OBJ_DESCR_PRIM(struct beacon_rssi_data, rssi, JSON_TOK_NUMBER),
};

static const struct json_obj_descr location_descr[] = {
    JSON_OBJ_DESCR_PRIM(struct location_data, x_est, JSON_TOK_NUMBER),
    JSON_OBJ_DESCR_PRIM(struct location_data, y_est, JSON_TOK_NUMBER),
    JSON_OBJ_DESCR_PRIM(struct location_data, x_kal, JSON_TOK_NUMBER),
    JSON_OBJ_DESCR_PRIM(struct location_data, y_kal, JSON_TOK_NUMBER),
    JSON_OBJ_DESCR_PRIM(struct location_data, timestamp, JSON_TOK_INT64),
    JSON_OBJ_DESCR_PRIM(struct location_data, avg_velocity, JSON_TOK_NUMBER),
    JSON_OBJ_DESCR_PRIM(struct location_data, total_distance, JSON_TOK_NUMBER),
    JSON_OBJ_DESCR_OBJ_ARRAY(
        struct location_data,
        beacons,
        NUM_KNOWN_NODES,
        beacons_len,
        beacon_descr,
        ARRAY_SIZE(beacon_descr)
    ),
};

static const struct json_obj_descr sniffer_descr[] = {
    JSON_OBJ_DESCR_PRIM(struct sniffer_data, type, JSON_TOK_STRING),
    JSON_OBJ_DESCR_PRIM(struct sniffer_data, name, JSON_TOK_STRING),
    JSON_OBJ_DESCR_PRIM(struct sniffer_data, mac_addr, JSON_TOK_STRING),
    JSON_OBJ_DESCR_PRIM(struct sniffer_data, major, JSON_TOK_NUMBER),
    JSON_OBJ_DESCR_PRIM(struct sniffer_data, minor, JSON_TOK_NUMBER),
    JSON_OBJ_DESCR_PRIM(struct sniffer_data, rssi, JSON_TOK_NUMBER),
    JSON_OBJ_DESCR_PRIM(struct sniffer_data, timestamp, JSON_TOK_INT64),
};

int encode_location_json(const struct location_data *loc, char *buffer, size_t buf_size)
{
    int ret;

    ret = json_obj_encode_buf(
        location_descr, 
        ARRAY_SIZE(location_descr), 
        loc, 
        buffer, 
        buf_size
    );
    
    return ret;
}

int encode_sniffer_json(const struct sniffer_data *sniff, char *buffer, size_t buf_size)
{
    int ret;

    ret = json_obj_encode_buf(
        sniffer_descr,
        ARRAY_SIZE(sniffer_descr),
        sniff,
        buffer,
        buf_size
    );
    
    return ret;
}