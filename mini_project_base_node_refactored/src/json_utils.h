#ifndef JSON_UTILS_H
#define JSON_UTILS_H

#include <stddef.h>

struct location_data {
    float x_est;
    float y_est;
    int timestamp;
};

// Returns number of bytes written, or negative error code
int encode_location_json(const struct location_data *loc, char *buffer, size_t buf_size);

#endif /* JSON_UTILS_H */