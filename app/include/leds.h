#pragma once
#include "common.h"
#include <stdatomic.h>

enum led {
	LED1, // GPIO16, blue
	LED2, // GPIO20
	LED3, // GPIO21, green
	LED_COUNT,
};

constexpr enum led LED_NEW_FILE = LED1; // blinks when a button starts a file
constexpr enum led LED_ERROR = LED2; // lit from the first error on
constexpr enum led LED_ACTIVITY = LED3; // blinks when data reaches the card

struct leds {
	int fd[LED_COUNT]; // -1 if that LED is missing
	atomic_bool error;
};

void leds_open(struct leds *leds);
void leds_close(struct leds *leds);

void led_set(struct leds *leds, enum led led, bool on);
void leds_set_all(struct leds *leds, bool on);

void leds_error(struct leds *leds);

struct blink {
	enum led led;
	u64 half_ns; // on time, and off time between blinks
	u64 next_ns; // next toggle
	u32 left; // toggles still to do
};

void blink_start(struct blink *b, struct leds *leds, u32 times, u64 now);
void blink_tick(struct blink *b, struct leds *leds, u64 now);
