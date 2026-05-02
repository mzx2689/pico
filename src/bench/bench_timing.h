#ifndef BENCH_TIMING_H
#define BENCH_TIMING_H

#include <stdint.h>

void bench_timing_init(void);

static inline uint32_t bench_cycle_now(void) {
    extern volatile uint32_t * const bench_dwt_cyccnt;
    return *bench_dwt_cyccnt;
}

static inline void bench_cycle_reset(void) {
    extern volatile uint32_t * const bench_dwt_cyccnt;
    *bench_dwt_cyccnt = 0;
}

uint64_t bench_us_now(void);

typedef struct {
    uint32_t n;
    uint64_t sum;
    uint32_t min;
    uint32_t max;
    uint32_t samples[1024];
} bench_stats_t;

void bench_stats_reset(bench_stats_t *s);
void bench_stats_add(bench_stats_t *s, uint32_t v);
uint32_t bench_stats_p50(const bench_stats_t *s);
uint32_t bench_stats_p99(const bench_stats_t *s);

#endif
