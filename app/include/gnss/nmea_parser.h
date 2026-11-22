#pragma once
#include "gnss/nmea.h"
#include <stddef.h>

bool nmea_parse_rmc(char const *fields, NmeaRmc *out);

bool nmea_parse_gga(char const *fields, NmeaGga *out);

bool nmea_dispatch(char const *line, NmeaMessage *out);
