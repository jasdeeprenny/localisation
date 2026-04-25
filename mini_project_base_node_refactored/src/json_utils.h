#ifndef JSON_UTILS_H
#define JSON_UTILS_H

#include <stddef.h>
#include "common.h"

// Returns number of bytes written, or negative error code
int encode_location_json(const struct location_data *loc, char *buffer, size_t buf_size);

int encode_sniffer_json(const struct sniffer_data *sniff, char *buffer, size_t buf_size);

#endif /* JSON_UTILS_H */