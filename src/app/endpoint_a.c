#include "endpoint_a.h"
#include "FreeRTOS.h"
#include "task.h"
#include "link/uart_link.h"
#include "link/framing.h"
#include "msg/msg_dispatch.h"
#include "msg/custom/msg_custom.h"
#include "msg/proto/msg_proto.h"
#include "messages.pb.h"
#include "app/endpoint_b.h"
#include "bench/bench_timing.h"
#include <string.h>
#include <stdio.h>

#define EPA_STACK 4096
static StaticTask_t epa_tcb;
static StackType_t  epa_stack[EPA_STACK];

static int send_imu(uart_link_t *u, msg_format_t fmt, uint16_t seq, uint16_t msg_id) {
    uint8_t payload[64];
    int n;
    if (fmt == MSG_FORMAT_PROTO) {
        pb_ImuSample s = pb_ImuSample_init_zero;
        s.ax = 100; s.ay = -200; s.az = 300;
        s.gx = -1;  s.gy = 2;    s.gz = -3;
        s.mx = 4;   s.my = -5;   s.mz = 6;
        s.timestamp_us = (uint32_t)bench_us_now();
        n = msg_proto_encode(MSG_TYPE_IMU_SAMPLE, &s, payload, sizeof payload);
    } else {
        msg_imu_sample_t s = {.ax=100,.ay=-200,.az=300,.gx=-1,.gy=2,.gz=-3,
                              .mx=4,.my=-5,.mz=6,.timestamp_us=(uint32_t)bench_us_now()};
        n = msg_custom_encode(MSG_TYPE_IMU_SAMPLE, &s, payload, sizeof payload);
    }
    if (n < 0) return -1;
    frame_header_t h = {
        .msg_type = MSG_TYPE_IMU_SAMPLE,
        .flags = (fmt == MSG_FORMAT_PROTO) ? FRAME_FLAG_PROTOBUF : 0,
        .msg_id = msg_id,
        .seq = seq,
    };
    return uart_link_send_frame(u, &h, payload, (size_t)n);
}

void endpoint_a_run_imu_stream(msg_format_t fmt, uint32_t n_frames, uint32_t period_us) {
    uart_link_t *tx = uart_link_get(UART_LINK_0);
    endpoint_b_begin_test(fmt);
    uint64_t t0 = bench_us_now();
    uint64_t next = t0;
    for (uint32_t i = 0; i < n_frames; i++) {
        send_imu(tx, fmt, (uint16_t)i, (uint16_t)i);
        next += period_us;
        uint64_t now = bench_us_now();
        if (now < next) {
            uint32_t delay_us = (uint32_t)(next - now);
            if (delay_us >= 1000) vTaskDelay(pdMS_TO_TICKS(delay_us / 1000));
        }
    }
    /* Drain time: 50 ms after last send to let RX finish. */
    vTaskDelay(pdMS_TO_TICKS(50));
    uint64_t t1 = bench_us_now();
    endpoint_b_stats_t s;
    endpoint_b_get_stats(&s);
    uint64_t dur_us = t1 - t0;
    uint32_t rate = (s.frames_ok * 1000000ull) / (dur_us ? dur_us : 1);
    uint32_t avg_gap = s.inter_arrival_samples ?
        (uint32_t)(s.inter_arrival_us_sum / s.inter_arrival_samples) : 0;
    printf("BUILD,system,%s,IMU_STREAM,period_us=%u,n=%u,frames_ok=%u,rate_fps=%u,avg_gap_us=%u,crc=%u,frame=%u,drops=%u,dec=%u\n",
           (fmt == MSG_FORMAT_PROTO) ? "proto" : "custom",
           (unsigned)period_us, (unsigned)n_frames,
           (unsigned)s.frames_ok, (unsigned)rate, (unsigned)avg_gap,
           (unsigned)s.crc_errors, (unsigned)s.frame_errors,
           (unsigned)s.dropped_frames, (unsigned)s.decode_errors);
}

int endpoint_a_handshake(uint32_t timeout_ms) {
    uart_link_t *tx = uart_link_get(UART_LINK_0);
    uart_link_t *rx = uart_link_get(UART_LINK_0);
    frame_header_t h = {.msg_type = MSG_TYPE_CMD_PING, .flags = 0, .msg_id = 0xAAAA, .seq = 0};
    endpoint_b_begin_test(MSG_FORMAT_CUSTOM);
    uart_link_send_frame(tx, &h, NULL, 0);
    frame_header_t r;
    uint8_t buf[32];
    int dec = uart_link_recv_frame(rx, &r, buf, sizeof buf, pdMS_TO_TICKS(timeout_ms));
    return (dec >= 0 && r.msg_type == MSG_TYPE_RESP && r.msg_id == 0xAAAA) ? 0 : -1;
}

static void epa_task(void *arg) {
    (void)arg;
    /* Real test plan filled in by main; this task just keeps the priority slot. */
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
}

void endpoint_a_start(void) {
#if configNUMBER_OF_CORES > 1
    TaskHandle_t h;
    h = xTaskCreateStatic(epa_task, "epA", EPA_STACK, NULL, 3, epa_stack, &epa_tcb);
    vTaskCoreAffinitySet(h, (UBaseType_t)1 << 0); /* pin to core 0 */
#else
    xTaskCreateStatic(epa_task, "epA", EPA_STACK, NULL, 3, epa_stack, &epa_tcb);
#endif
}
