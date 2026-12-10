CROSS_COMPILE ?=
ifeq ($(origin CC),default)
	CC := $(CROSS_COMPILE)gcc
endif

APP_CFLAGS := -std=gnu23 -Wall -Wextra -Iinclude -MMD -MP

BUILD := build/$(shell $(CC) -dumpmachine)
SRCS := $(wildcard src/*.c src/gnss/*.c src/init/*.c)
OBJS := $(patsubst src/%.c,$(BUILD)/%.o,$(SRCS))

TARGET := $(BUILD)/motion-logger

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) $(LDFLAGS) -pthread -o $@ $^ -lm

$(BUILD)/%.o: src/%.c
	@mkdir -p $(@D)
	$(CC) $(APP_CFLAGS) $(CFLAGS) -c -o $@ $<

HOST_CC ?= cc
TEST_BUILD := build/host-test
TEST_CFLAGS := $(APP_CFLAGS) -g -fsanitize=address,undefined
NMEA_SRCS := src/gnss/nmea_framer.c src/gnss/nmea_parser.c
UBX_SRCS := src/gnss/ubx_parser.c src/gnss/ubx_dispatch.c src/gnss/ubx_frame.c

test: $(TEST_BUILD)/test_nmea $(TEST_BUILD)/test_ubx
	$(TEST_BUILD)/test_nmea
	$(TEST_BUILD)/test_ubx

$(TEST_BUILD)/test_nmea: tests/test_nmea.c $(NMEA_SRCS) | $(TEST_BUILD)
	$(HOST_CC) $(TEST_CFLAGS) -o $@ $^

# Links the NMEA framer too, for the mixed-stream test
$(TEST_BUILD)/test_ubx: tests/test_ubx.c $(UBX_SRCS) src/gnss/nmea_framer.c | $(TEST_BUILD)
	$(HOST_CC) $(TEST_CFLAGS) -o $@ $^

$(TEST_BUILD):
	mkdir -p $@

clean:
	rm -rf build

-include $(patsubst %.o,%.d,$(OBJS))

.PHONY: all clean test

