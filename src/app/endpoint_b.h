#ifndef ENDPOINT_B_H
#define ENDPOINT_B_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "msg/msg_dispatch.h"

typedef struct {
    uint32_t frames_ok;
    uint32_t crc_errors;
    uint32_t frame_errors;
    uint32_t dropped_frames;       /* sequence gaps */
    uint32_t decode_errors;
    uint32_t last_seq;
    uint64_t last_rx_us;
    uint64_t inter_arrival_us_sum;
    uint32_t inter_arrival_samples;
} endpoint_b_stats_t;

/* Reset stats and (re)configure the format the receiver should expect. */
void endpoint_b_begin_test(msg_format_t fmt);

/* Snapshot current stats. */
void endpoint_b_get_stats(endpoint_b_stats_t *out);

/* Start the endpoint_b RX task. Call once at startup. */
void endpoint_b_start(void);

#endif
