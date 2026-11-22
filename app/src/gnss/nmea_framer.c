#include "common.h"
#include "gnss/nmea_framer.h"

static int hex_val(u8 c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'A' && c <= 'F')
		return c - 'A' + 10;
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	return -1;
}

// Starts a new sentence with the $ already consumed.
static void begin(struct nmea_framer *framer)
{
	framer->line[0] = '$';
	framer->received = 1;
	framer->xor_crc = 0;
	framer->received_crc = 0;
	framer->state = NMEA_PAYLOAD;
}

// Drops the sentence in progress and accounts for its bytes.
static enum nmea_framer_result discard(struct nmea_framer *framer, u32 *reason)
{
	++*reason;
	framer->stats.bytes_discarded += (u32)framer->received;
	framer->received = 0;
	framer->state = NMEA_IDLE;
	return NMEA_END_DISCARD;
}

// Appends one byte; keeps one slot free for the terminating NUL.
static bool append(struct nmea_framer *framer, u8 byte)
{
	if (framer->received >= NMEA_LINE_MAX - 1)
		return false;
	framer->line[framer->received++] = (char)byte;
	return true;
}

enum nmea_framer_result nmea_feed(struct nmea_framer *framer, u8 byte)
{
	if (byte == '$') {
		enum nmea_framer_result res = NMEA_INPROGRESS;
		if (framer->state != NMEA_IDLE)
			res = discard(framer, &framer->stats.resyncs);
		begin(framer);
		return res;
	}

	switch (framer->state) {
	case NMEA_IDLE:
		if (byte != '\r' && byte != '\n')
			++framer->stats.bytes_skipped;
		return NMEA_INPROGRESS;

	case NMEA_PAYLOAD:
		if (byte == '*') {
			if (!append(framer, byte))
				return discard(framer, &framer->stats.overflow);
			framer->state = NMEA_CK1;
			return NMEA_INPROGRESS;
		}
		// NMEA must be printable ASCII
		if (byte < 0x20 || byte > 0x7E)
			return discard(framer, &framer->stats.truncated);
		if (!append(framer, byte))
			return discard(framer, &framer->stats.overflow);
		framer->xor_crc ^= byte;
		return NMEA_INPROGRESS;

	case NMEA_CK1:
	case NMEA_CK2: {
		int v = hex_val(byte);
		if (v < 0)
			return discard(framer, &framer->stats.truncated);
		if (!append(framer, byte))
			return discard(framer, &framer->stats.overflow);
		framer->received_crc = (u8)(framer->received_crc << 4 | v);

		if (framer->state == NMEA_CK1) {
			framer->state = NMEA_CK2;
			return NMEA_INPROGRESS;
		}

		if (framer->received_crc != framer->xor_crc)
			return discard(framer, &framer->stats.bad_checksum);

		framer->line[framer->received] = '\0';
		framer->received = 0;
		framer->state = NMEA_IDLE;
		++framer->stats.lines_ok;
		return NMEA_END_OK;
	}
	}
	unreachable();
}
