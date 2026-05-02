#include "bench_timing.h"
#include "pico/time.h"
#include <stdlib.h>
#include <string.h>

#define DWT_BASE       0xE0001000u
#define DWT_CTRL       (*(volatile uint32_t *)(DWT_BASE + 0x000))
#define DWT_CYCCNT     (*(volatile uint32_t *)(DWT_BASE + 0x004))
#define DEMCR          (*(volatile uint32_t *)0xE000EDFCu)
#define DEMCR_TRCENA   (1u << 24)
#define DWT_CTRL_CYCCNTENA 1u

volatile uint32_t * const bench_dwt_cyccnt = (volatile uint32_t *)(DWT_BASE + 0x004);

void bench_timing_init(void) {
    DEMCR |= DEMCR_TRCENA;
    DWT_CYCCNT = 0;
    DWT_CTRL |= DWT_CTRL_CYCCNTENA;
}

uint64_t bench_us_now(void) {
    return to_us_since_boot(get_absolute_time());
}

void bench_stats_reset(bench_stats_t *s) {
    memset(s, 0, sizeof *s);
    s->min = UINT32_MAX;
}

void bench_stats_add(bench_stats_t *s, uint32_t v) {
    if (s->n < (sizeof s->samples / sizeof s->samples[0])) s->samples[s->n] = v;
    s->n++;
    s->sum += v;
    if (v < s->min) s->min = v;
    if (v > s->max) s->max = v;
}

static int cmp_u32(const void *a, const void *b) {
    uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
    return (x < y) ? -1 : (x > y);
}

static uint32_t percentile(const bench_stats_t *s, uint32_t pct) {
    uint32_t n = s->n; if (n == 0) return 0;
    if (n > sizeof s->samples / sizeof s->samples[0]) n = sizeof s->samples / sizeof s->samples[0];
    uint32_t copy[1024];
    memcpy(copy, s->samples, n * sizeof copy[0]);
    qsort(copy, n, sizeof copy[0], cmp_u32);
    uint32_t idx = (pct * (n - 1)) / 100;
    return copy[idx];
}

uint32_t bench_stats_p50(const bench_stats_t *s) { return percentile(s, 50); }
uint32_t bench_stats_p99(const bench_stats_t *s) { return percentile(s, 99); }
