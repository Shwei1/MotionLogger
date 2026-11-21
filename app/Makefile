CROSS_COMPILE ?=
ifeq ($(origin CC),default)
	CC := $(CROSS_COMPILE)gcc
endif

APP_CFLAGS := -std=gnu23 -Wall -Wextra -Iinclude -MMD -MP

BUILD := build/$(shell $(CC) -dumpmachine)
SRCS := $(wildcard src/*.c)
OBJS := $(patsubst src/%.c,$(BUILD)/%.o,$(SRCS))

all: $(OBJS)

$(BUILD)/%.o: src/%.c | $(BUILD)
	$(CC) $(APP_CFLAGS) $(CFLAGS) -c -o $@ $<

$(BUILD):
	mkdir -p $@

HOST_CC ?= cc
TEST_BUILD := build/host-test
GNSS_PURE := src/nmea.c src/gnss_clock.c src/ubx.c

test: $(TEST_BUILD)/test_gnss
	$<

$(TEST_BUILD)/test_gnss: tests/test_gnss.c $(GNSS_PURE) | $(TEST_BUILD)
	$(HOST_CC) $(APP_CFLAGS) -g -fsanitize=address,undefined -o $@ tests/test_gnss.c $(GNSS_PURE)

$(TEST_BUILD):
	mkdir -p $@

clean:
	rm -rf build

-include $(patsubst %.o,%.d,$(OBJS))

.PHONY: all clean test

