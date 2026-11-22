#include "gnss/ubx_parser.h"
#include "gnss/ubx.h"

static void parser_resync(struct ubx_parser *parser)
{
	parser->ck_a = 0;
	parser->ck_b = 0;
	parser->idx = 0;
	parser->len = 0;
	parser->cls = 0;
	parser->id = 0;
	parser->state = UBX_STATE_SYNC1;
}

static enum ubx_parser_result parser_discard(struct ubx_parser *parser)
{
	parser_resync(parser);
	return UBX_END_DISCARD;
}

static void parser_advance_cksums(struct ubx_parser *parser, u8 byte)
{
	parser->ck_a += byte;
	parser->ck_b += parser->ck_a;
}

enum ubx_parser_result ubx_feed(struct ubx_parser *parser, u8 b)
{
	switch (parser->state) {
	case UBX_STATE_SYNC1:
		if (b == UBX_SYNC1)
			parser->state = UBX_STATE_SYNC2;
		return UBX_INPROGRESS;

	case UBX_STATE_SYNC2:
		if (b == UBX_SYNC2) {
			// Clear the previous frame only now, so it stays readable
			// after UBX_END_OK until a new one really begins
			parser_resync(parser);
			parser->state = UBX_STATE_CLASS;
		} else if (b != UBX_SYNC1) {
			// 0xB5 0xB5 0x62: the second 0xB5 may be the real start,
			// so stay in SYNC2 for it
			parser->state = UBX_STATE_SYNC1;
		}
		return UBX_INPROGRESS;

	case UBX_STATE_CLASS:
		parser->cls = b;
		parser_advance_cksums(parser, b);
		parser->state = UBX_STATE_ID;
		return UBX_INPROGRESS;

	case UBX_STATE_ID:
		parser->id = b;
		parser_advance_cksums(parser, b);
		parser->state = UBX_STATE_LENLO;
		return UBX_INPROGRESS;

	case UBX_STATE_LENLO:
		parser->len = b;
		parser_advance_cksums(parser, b);
		parser->state = UBX_STATE_LENHI;
		return UBX_INPROGRESS;

	case UBX_STATE_LENHI:
		parser->len |= (u16)(b << 8); // little endian
		parser_advance_cksums(parser, b);
		// Check before reading the payload: a corrupted length must not
		// make us write past buf
		if (parser->len > UBX_LINE_MAX)
			return parser_discard(parser);
		parser->state = parser->len ? UBX_STATE_PAYLOAD : UBX_STATE_CKA;
		return UBX_INPROGRESS;

	case UBX_STATE_PAYLOAD:
		parser->buf[parser->idx++] = b;
		parser_advance_cksums(parser, b);
		if (parser->idx == parser->len)
			parser->state = UBX_STATE_CKA;
		return UBX_INPROGRESS;

	case UBX_STATE_CKA:
		if (b != parser->ck_a)
			return parser_discard(parser);
		parser->state = UBX_STATE_CKB;
		return UBX_INPROGRESS;

	case UBX_STATE_CKB:
		if (b != parser->ck_b)
			return parser_discard(parser);
		parser->state =
			UBX_STATE_SYNC1; // keep cls/id/len/buf for the caller
		return UBX_END_OK;
	}
	unreachable();
}
