#include "leds.h"
#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>

void leds_open(struct leds *leds)
{
	atomic_init(&leds->error, false);
	for (int i = 0; i < LED_COUNT; ++i) {
		char path[64];
		snprintf(path, sizeof path, "/sys/class/leds/led%d/brightness",
			 i + 1);
		leds->fd[i] = open(path, O_WRONLY | O_CLOEXEC);
		if (leds->fd[i] < 0)
			perror(path);
		led_set(leds, i, false);
	}
}

void leds_close(struct leds *leds)
{
	for (int i = 0; i < LED_COUNT; ++i) {
		if (leds->fd[i] < 0)
			continue;
		led_set(leds, i, false);
		close(leds->fd[i]);
		leds->fd[i] = -1;
	}
}

void led_set(struct leds *leds, enum led led, bool on)
{
	if (!leds || leds->fd[led] < 0)
		return;
	(void)!pwrite(leds->fd[led], on ? "1" : "0", 1, 0);
}

void leds_set_all(struct leds *leds, bool on)
{
	for (int i = 0; i < LED_COUNT; ++i)
		led_set(leds, i,
			on || (i == LED_ERROR && atomic_load(&leds->error)));
}

void leds_error(struct leds *leds)
{
	if (leds && !atomic_exchange(&leds->error, true))
		led_set(leds, LED_ERROR, true);
}

void blink_start(struct blink *b, struct leds *leds, u32 times, u64 now)
{
	b->left = 2 * times;
	b->next_ns = now;
	blink_tick(b, leds, now);
}

void blink_tick(struct blink *b, struct leds *leds, u64 now)
{
	if (!b->left || now < b->next_ns)
		return;
	led_set(leds, b->led, b->left % 2 == 0); // even: switch on
	--b->left;
	b->next_ns = now + b->half_ns;
}
