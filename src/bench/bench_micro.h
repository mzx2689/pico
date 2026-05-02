#ifndef BENCH_MICRO_H
#define BENCH_MICRO_H

#include <stdint.h>
#include "msg/msg_dispatch.h"

/* Run N encode+decode iterations in a critical section. Print one CSV row per iter.
 * Returns 0 on success, -1 if any iteration self-check fails. */
int bench_micro_run_one(msg_format_t fmt, uint8_t msg_type,
                        const void *src_msg, void *scratch_msg,
                        const char *value_label, uint32_t iterations);

void bench_micro_print_header(void);

#endif
