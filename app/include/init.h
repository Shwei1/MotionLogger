#pragma once
#include "poller.h"
#include "common.h"

// Opens the GNSS UART, finds its baud rate and configures the module:
// RMC + GGA only, 115200 baud, 5 Hz. On success sets ctx->fd (non-blocking)
// and returns 0; on failure returns -1 with ctx->fd = -1. Blocks for up to a
// few seconds, so call it before starting the poll loop.
int uart_init(char const *path, struct gnss_ctx *ctx);

// Requests the GNSS PPS GPIO (line 22 on the RP1 chip) for rising-edge events.
// Returns a non-blocking fd that yields struct gpio_v2_line_event on each
// edge, timestamped with CLOCK_MONOTONIC, or -1 on failure.
int pps_open(void);
