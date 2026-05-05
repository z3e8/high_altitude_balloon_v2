#ifndef HAB_GPS_H
#define HAB_GPS_H

#include <stdbool.h>
#include <stddef.h>

#include "hab_types.h"

#define HAB_GPS_LINE_BUFFER_LEN 128U

// rolling nmea line buffer state
typedef struct {
    char line[HAB_GPS_LINE_BUFFER_LEN];
    size_t length;
} hab_gps_parser_t;

// initialize parser line buffer
void hab_gps_parser_init(hab_gps_parser_t *parser);
// consume bytes and parse supported nmea messages
bool hab_gps_parser_consume(hab_gps_parser_t *parser, char byte, hab_gps_data_t *gps_data);

#endif
