#include "bench_micro.h"
#include "bench_timing.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include <string.h>

#define MICRO_BUF_SIZE 1536

static const char *fmt_name(msg_format_t f) {
    return (f == MSG_FORMAT_PROTO) ? "proto" : "custom";
}

void bench_micro_print_header(void) {
    printf("build,regime,format,msg_type,value,iter,cycles_enc,cycles_dec,wire_bytes\n");
}

int bench_micro_run_one(msg_format_t fmt, uint8_t msg_type,
                        const void *src_msg, void *scratch_msg,
                        const char *value_label, uint32_t iterations) {
    static uint8_t buf[MICRO_BUF_SIZE];

    /* Warmup: one untimed iteration to pre-fill caches and validate encoder. */
    int n0 = msg_dispatch_encode(fmt, msg_type, src_msg, buf, sizeof buf);
    if (n0 < 0) { printf("# encode failed during warmup\n"); return -1; }
    int d0 = msg_dispatch_decode(fmt, msg_type, buf, n0, scratch_msg, MICRO_BUF_SIZE);
    if (d0 < 0) { printf("# decode failed during warmup\n"); return -1; }

    for (uint32_t i = 0; i < iterations; i++) {
        uint32_t cyc_enc, cyc_dec;
        int n;
        taskENTER_CRITICAL();
        bench_cycle_reset();
        n = msg_dispatch_encode(fmt, msg_type, src_msg, buf, sizeof buf);
        cyc_enc = bench_cycle_now();
        bench_cycle_reset();
        (void)msg_dispatch_decode(fmt, msg_type, buf, n, scratch_msg, MICRO_BUF_SIZE);
        cyc_dec = bench_cycle_now();
        taskEXIT_CRITICAL();

        printf("BUILD,micro,%s,0x%02X,%s,%u,%u,%u,%d\n",
               fmt_name(fmt), msg_type, value_label,
               (unsigned)i, (unsigned)cyc_enc, (unsigned)cyc_dec, n);
    }
    return 0;
}
