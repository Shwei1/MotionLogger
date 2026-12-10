#pragma once
#include "common.h"

enum button_action : u8 {
	BUTTON_MARK, // short press
	BUTTON_NEW_FILE, // held for BUTTON_HOLD_NS
};

constexpr u64 BUTTON_HOLD_NS = 3'000'000'000ull;

struct button_event {
	s64 ts; // CLOCK_MONOTONIC of the press
	u32 mark_id; // BUTTON_MARK: 1, 2, ... counted per run
	u8 action; // enum button_action
};

struct mark_sample {
	s64 ts;
	u32 id;
};

int button_open(unsigned key);
