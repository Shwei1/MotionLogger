#include "gnss/nmea_parser.h"
#include "gnss/nmea.h"
#include <string.h>

struct nmea_field {
	char const *s;
	size_t len;
};

struct nmea_cursor {
	char const *p;
	bool done;
};

// One field of a nmea sentence that points into the line
static struct nmea_field next_field(struct nmea_cursor *c)
{
	struct nmea_field f = { c->p, 0 };
	if (c->done)
		return f;
	while (c->p[f.len] != ',' && c->p[f.len] != '*' && c->p[f.len] != '\0')
		++f.len;
	char end = c->p[f.len];
	c->p += f.len + (end == ',');
	c->done = (end != ',');
	return f;
}

static bool parse_fixed(struct nmea_field f, int decimals, s64 *out)
{
	usize i = 0;
	bool neg = (f.len > 0 && f.s[0] == '-');
	if (neg)
		++i;
	s64 v = 0;
	int frac = -1; // -1 before '.', else fraction digits consumed
	bool any = false;
	for (; i < f.len; ++i) {
		char ch = f.s[i];
		if (ch == '.') {
			if (frac >= 0)
				return false;
			frac = 0;
			continue;
		}
		if (ch < '0' || ch > '9')
			return false;
		any = true;
		if (frac >= 0) {
			if (frac == decimals)
				continue;
			++frac;
		}
		if (v > 100'000'000'000'000)
			return false;
		v = v * 10 + (ch - '0');
	}
	if (!any)
		return false;
	for (int k = frac < 0 ? 0 : frac; k < decimals; ++k)
		v *= 10;
	*out = neg ? -v : v;
	return true;
}

// "hhmmss.sss"
static bool parse_time(struct nmea_field f, struct nmea_time *t)
{
	s64 v;
	if (!parse_fixed(f, 3, &v) || v < 0)
		return false;
	t->hour = (u8)(v / 10'000'000);
	t->min = (u8)(v / 100'000 % 100);
	t->sec = (u8)(v / 1000 % 100);
	t->ms = (u16)(v % 1000);
	return v < 240'000'000 && t->min < 60 &&
	       t->sec <= 60; // 60 = leap second
}

// "ddmmyy"
static bool parse_date(struct nmea_field f, struct nmea_date *d)
{
	s64 v;
	if (f.len != 6 || !parse_fixed(f, 0, &v))
		return false;
	d->day = (u8)(v / 10'000);
	d->month = (u8)(v / 100 % 100);
	d->year = (u16)(2000 + v % 100);
	return d->day >= 1 && d->day <= 31 && d->month >= 1 && d->month <= 12;
}

static bool parse_coord(struct nmea_field val, struct nmea_field hemi,
			s32 *out_e7)
{
	s64 v;
	if (!parse_fixed(val, 5, &v) || v < 0 || hemi.len != 1)
		return false;
	s64 deg = v / 10'000'000;
	s64 min_e5 = v % 10'000'000; // minutes * 1e5
	if (min_e5 >= 6'000'000)
		return false;
	s64 e7 = deg * 10'000'000 + (min_e5 * 100 + 30) / 60;
	switch (hemi.s[0]) {
	case 'N':
	case 'S':
		if (e7 > 900'000'000)
			return false;
		break;
	case 'E':
	case 'W':
		if (e7 > 1'800'000'000)
			return false;
		break;
	default:
		return false;
	}
	if (hemi.s[0] == 'S' || hemi.s[0] == 'W')
		e7 = -e7;
	*out_e7 = (s32)e7;
	return true;
}

bool nmea_parse_rmc(char const *fields, struct nmea_rmc *out)
{
	struct nmea_cursor c = { .p = fields };
	struct nmea_field t = next_field(&c);
	struct nmea_field st = next_field(&c);
	struct nmea_field lat = next_field(&c);
	struct nmea_field ns = next_field(&c);
	struct nmea_field lon = next_field(&c);
	struct nmea_field ew = next_field(&c);
	struct nmea_field spd = next_field(&c);
	struct nmea_field crs = next_field(&c);
	struct nmea_field date = next_field(&c);
	s64 v;

	*out = (struct nmea_rmc){};

	if (t.len) {
		if (!parse_time(t, &out->time))
			return false;
		out->valid |= RMC_VALID_TIME;
	}

	out->active = (st.len == 1 && st.s[0] == 'A');

	if (lat.len || lon.len) {
		if (!parse_coord(lat, ns, &out->lat_e7) ||
		    !parse_coord(lon, ew, &out->lon_e7)) {
			return false;
		}
		out->valid |= RMC_VALID_POS;
	}

	if (spd.len) {
		// knots * 1000 -> mm/s: 1 kn = 1852/3600 m/s, so * 1852/3600 = * 463/900
		if (!parse_fixed(spd, 3, &v) || v < 0)
			return false;
		out->speed_mm_s = (u32)((v * 463 + 450) / 900);
		out->valid |= RMC_VALID_SPEED;
	}

	if (crs.len) {
		if (!parse_fixed(crs, 2, &v) || v < 0 || v > 36'000)
			return false;
		out->course_cdeg = (u16)(v % 36'000); // 360.00 == 0.00
		out->valid |= RMC_VALID_COURSE;
	}

	if (date.len) {
		if (!parse_date(date, &out->date))
			return false;
		out->valid |= RMC_VALID_DATE;
	}

	return true;
}

// Fields after "GGA,": time, lat, N/S, lon, E/W, quality, sats, hdop,
// alt, 'M', geoid_sep, 'M', dgps_age, dgps_station
bool nmea_parse_gga(char const *fields, struct nmea_gga *out)
{
	struct nmea_cursor c = { .p = fields };
	struct nmea_field t = next_field(&c);
	struct nmea_field lat = next_field(&c);
	struct nmea_field ns = next_field(&c);
	struct nmea_field lon = next_field(&c);
	struct nmea_field ew = next_field(&c);
	struct nmea_field q = next_field(&c);
	struct nmea_field sats = next_field(&c);
	struct nmea_field hdop = next_field(&c);
	struct nmea_field alt = next_field(&c);
	(void)next_field(&c); // altitude unit, always 'M'
	struct nmea_field sep = next_field(&c);
	s64 v;

	*out = (struct nmea_gga){};

	if (t.len) {
		if (!parse_time(t, &out->time))
			return false;
		out->valid |= GGA_VALID_TIME;
	}

	if (lat.len || lon.len) {
		if (!parse_coord(lat, ns, &out->lat_e7) ||
		    !parse_coord(lon, ew, &out->lon_e7)) {
			return false;
		}
		out->valid |= GGA_VALID_POS;
	}

	// No valid bit: empty quality means no fix, empty sats means zero.
	if (q.len) {
		if (!parse_fixed(q, 0, &v) || v < 0 || v > 9)
			return false;
		out->quality = (enum gnss_fix_quality)v;
	}
	if (sats.len) {
		if (!parse_fixed(sats, 0, &v) || v < 0 || v > 255)
			return false;
		out->num_sats = (u8)v;
	}

	if (hdop.len) {
		if (!parse_fixed(hdop, 2, &v) || v < 0 || v > UINT16_MAX)
			return false;
		out->hdop_c = (u16)v;
		out->valid |= GGA_VALID_HDOP;
	}

	// Altitude and geoid separation together give ellipsoid height, so they
	// share one valid bit. Separation may be empty on some receivers.
	if (alt.len) {
		if (!parse_fixed(alt, 3, &v) || v < -1'000'000 ||
		    v > 100'000'000) {
			return false;
		}
		out->alt_mm = (s32)v;
		if (sep.len) {
			if (!parse_fixed(sep, 3, &v) || v < -1'000'000 ||
			    v > 1'000'000) {
				return false;
			}
			out->geoid_sep_mm = (s32)v;
		}
		out->valid |= GGA_VALID_ALT;
	}

	return true;
}

// line with the checksum already verified by the framer.
// Returns false for sentence types we don't handle or malformed fields.
bool nmea_dispatch(char const *line, struct nmea_message *out)
{
	if (line[0] != '$' || strlen(line) < 7)
		return false;
	char const *type = line + 3; // skip '$' and the two char id
	if (strncmp(type, "RMC,", 4) == 0) {
		out->kind = NMEA_MSG_RMC;
		return nmea_parse_rmc(type + 4, &out->rmc);
	}
	if (strncmp(type, "GGA,", 4) == 0) {
		out->kind = NMEA_MSG_GGA;
		return nmea_parse_gga(type + 4, &out->gga);
	}
	return false; // Valid but we don't care
}
