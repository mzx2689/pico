#include "FreeRTOS.h"
#include "task.h"
#include "pico/stdlib.h"
#include "bench/bench_timing.h"
#include "bench/bench_micro.h"
#include "link/uart_link.h"
#include "app/endpoint_a.h"
#include "app/endpoint_b.h"
#include "msg/custom/msg_custom.h"
#include "msg/proto/msg_proto.h"
#include "messages.pb.h"
#include <stdio.h>
#include <string.h>

static StaticTask_t bench_tcb;
static StackType_t  bench_stack[2048];

#define BUILD_TAG (configNUMBER_OF_CORES == 1 ? "pico_bench_1core" : "pico_bench_2core")

static void bench_task(void *arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(2000));
    bench_timing_init();
    uart_link_init_all(1000000);  /* 1 Mbaud */
    endpoint_b_start();
    endpoint_a_start();
    vTaskDelay(pdMS_TO_TICKS(100));

    if (endpoint_a_handshake(500) != 0) {
        printf("SELFCHECK FAIL: handshake\n");
        for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
    }
    printf("SELFCHECK OK\n");
    printf("# build=%s cores=%u baud=1000000\n", BUILD_TAG, (unsigned)configNUMBER_OF_CORES);

    /* Microbench (existing) */
    bench_micro_print_header();

    msg_imu_sample_t imu_c = {.ax=100,.ay=-200,.az=300,.gx=-1,.gy=2,.gz=-3,
                              .mx=4,.my=-5,.mz=6,.timestamp_us=0x12345678};
    msg_imu_sample_t imu_c_scratch;
    bench_micro_run_one(MSG_FORMAT_CUSTOM, MSG_TYPE_IMU_SAMPLE, &imu_c, &imu_c_scratch, "-", 1000);

    pb_ImuSample imu_p = pb_ImuSample_init_zero;
    imu_p.ax = 100; imu_p.ay = -200; imu_p.az = 300;
    imu_p.gx = -1;  imu_p.gy = 2;    imu_p.gz = -3;
    imu_p.mx = 4;   imu_p.my = -5;   imu_p.mz = 6;
    imu_p.timestamp_us = 0x12345678;
    pb_ImuSample imu_p_scratch;
    bench_micro_run_one(MSG_FORMAT_PROTO, MSG_TYPE_IMU_SAMPLE, &imu_p, &imu_p_scratch, "-", 1000);

    int32_t sweep[] = { 0, 127, 16384, 0x7FFFFFFF };
    const char *labels[] = { "0", "127", "16384", "INT32_MAX" };
    for (int i = 0; i < 4; i++) {
        msg_varint_probe_t v_c = {.value = sweep[i]};
        msg_varint_probe_t v_c_s;
        bench_micro_run_one(MSG_FORMAT_CUSTOM, MSG_TYPE_VARINT_PROBE, &v_c, &v_c_s, labels[i], 1000);

        pb_VarintProbe v_p = {.value = sweep[i]};
        pb_VarintProbe v_p_s;
        bench_micro_run_one(MSG_FORMAT_PROTO, MSG_TYPE_VARINT_PROBE, &v_p, &v_p_s, labels[i], 1000);
    }
    printf("MICRO DONE\n");

    /* System: IMU_STREAM */
    endpoint_a_run_imu_stream(MSG_FORMAT_CUSTOM, 1000, 1000); /* 1 kHz IMU, 1 s */
    endpoint_a_run_imu_stream(MSG_FORMAT_PROTO,  1000, 1000);
    endpoint_a_run_imu_stream(MSG_FORMAT_CUSTOM, 5000, 200);  /* 5 kHz */
    endpoint_a_run_imu_stream(MSG_FORMAT_PROTO,  5000, 200);

    printf("SYSTEM IMU_STREAM DONE\n");
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
}

int main(void) {
    stdio_init_all();
    xTaskCreateStatic(bench_task, "bench", 2048, NULL, 4, bench_stack, &bench_tcb);
    vTaskStartScheduler();
    for (;;) { }
}
