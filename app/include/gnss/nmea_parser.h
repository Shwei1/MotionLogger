#pragma once
#include "gnss/nmea.h"
#include <stddef.h>

bool nmea_parse_rmc(char const *fields, struct nmea_rmc *out);

bool nmea_parse_gga(char const *fields, struct nmea_gga *out);

bool nmea_dispatch(char const *line, struct nmea_message *out);
