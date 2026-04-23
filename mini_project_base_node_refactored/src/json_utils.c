#include "json_utils.h"
#include <zephyr/data/json.h>

static const struct json_obj_descr location_descr[] = {
    JSON_OBJ_DESCR_PRIM(struct location_data, x_est, JSON_TOK_FLOAT),
    JSON_OBJ_DESCR_PRIM(struct location_data, y_est, JSON_TOK_FLOAT),
    JSON_OBJ_DESCR_PRIM(struct location_data, timestamp, JSON_TOK_NUMBER),
};

int encode_location_json(const struct location_data *loc, char *buffer, size_t buf_size)
{
    ssize_t ret = json_obj_encode_buf(
        location_descr, ARRAY_SIZE(location_descr),
        loc, buffer, buf_size
    );
    
    return (int)ret;
}