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

clean: rm -rf build

-include $(patsubst %.o,%.d,$(OBJS))

.PHONY: all clean

