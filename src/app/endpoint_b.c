#include "endpoint_b.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "link/uart_link.h"
#include "link/framing.h"
#include "msg/msg_dispatch.h"
#include "msg/custom/msg_custom.h"
#include "msg/proto/msg_proto.h"
#include "messages.pb.h"
#include "bench/bench_timing.h"
#include <string.h>
#include <stdio.h>

#define EPB_STACK 4096

static StaticTask_t epb_tcb;
static StackType_t  epb_stack[EPB_STACK];
static endpoint_b_stats_t g_stats;
static msg_format_t       g_fmt;
static SemaphoreHandle_t  g_stats_lock;
static StaticSemaphore_t  g_stats_lock_storage;

static void respond(uart_link_t *back, const frame_header_t *req) {
    /* Echo a RESP with status=0 and 4-byte value = req->msg_id (helps RTT tests). */
    uint8_t resp_payload[64];
    int n;
    if (g_fmt == MSG_FORMAT_PROTO) {
        pb_Resp r = pb_Resp_init_zero;
        r.status = 0;
        r.value.size = 4;
        memcpy(r.value.bytes, &req->msg_id, 2);
        memset(r.value.bytes + 2, 0, 2);
        n = msg_proto_encode(MSG_TYPE_RESP, &r, resp_payload, sizeof resp_payload);
    } else {
        msg_resp_t r = {.status = 0, .value_len = 4};
        memcpy(r.value, &req->msg_id, 2);
        memset(r.value + 2, 0, 2);
        n = msg_custom_encode(MSG_TYPE_RESP, &r, resp_payload, sizeof resp_payload);
    }
    if (n < 0) return;
    frame_header_t hr = {
        .msg_type = MSG_TYPE_RESP,
        .flags = (g_fmt == MSG_FORMAT_PROTO) ? FRAME_FLAG_PROTOBUF : 0,
        .msg_id = req->msg_id,
        .seq = 0,
    };
    uart_link_send_frame(back, &hr, resp_payload, (size_t)n);
}

static void epb_task(void *arg) {
    (void)arg;
    uart_link_t *rx = uart_link_get(UART_LINK_1);
    uart_link_t *tx = uart_link_get(UART_LINK_1); /* same UART for response back to A */
    static uint8_t payload[FRAMING_MAX_PAYLOAD];

    for (;;) {
        frame_header_t h;
        int dec = uart_link_recv_frame(rx, &h, payload, sizeof payload, portMAX_DELAY);
        uint64_t now_us = bench_us_now();
        xSemaphoreTake(g_stats_lock, portMAX_DELAY);
        if (dec == -1) g_stats.crc_errors++;
        else if (dec == -2) g_stats.frame_errors++;
        else if (dec >= 0) {
            g_stats.frames_ok++;
            if (g_stats.frames_ok > 1) {
                uint16_t expected = (uint16_t)(g_stats.last_seq + 1);
                if (h.seq != expected) g_stats.dropped_frames += (uint16_t)(h.seq - expected);
                uint64_t delta = now_us - g_stats.last_rx_us;
                g_stats.inter_arrival_us_sum += delta;
                g_stats.inter_arrival_samples++;
            }
            g_stats.last_seq = h.seq;
            g_stats.last_rx_us = now_us;

            /* Decode payload into a scratch buffer to validate. */
            static uint8_t scratch[sizeof(pb_BlobChunk)]; /* large enough for any */
            int dr = msg_dispatch_decode(g_fmt, h.msg_type, payload, h.payload_len, scratch, sizeof scratch);
            if (dr < 0) g_stats.decode_errors++;

            /* Respond if it's a request type. */
            if (h.msg_type == MSG_TYPE_CMD_PING ||
                h.msg_type == MSG_TYPE_CMD_GET_TELEMETRY) {
                xSemaphoreGive(g_stats_lock);
                respond(tx, &h);
                continue;
            }
        }
        xSemaphoreGive(g_stats_lock);
    }
}

void endpoint_b_begin_test(msg_format_t fmt) {
    xSemaphoreTake(g_stats_lock, portMAX_DELAY);
    memset(&g_stats, 0, sizeof g_stats);
    g_fmt = fmt;
    xSemaphoreGive(g_stats_lock);
}

void endpoint_b_get_stats(endpoint_b_stats_t *out) {
    xSemaphoreTake(g_stats_lock, portMAX_DELAY);
    *out = g_stats;
    xSemaphoreGive(g_stats_lock);
}

void endpoint_b_start(void) {
    g_stats_lock = xSemaphoreCreateMutexStatic(&g_stats_lock_storage);
#if configNUMBER_OF_CORES > 1
    TaskHandle_t h;
    h = xTaskCreateStatic(epb_task, "epB", EPB_STACK, NULL, 4, epb_stack, &epb_tcb);
    vTaskCoreAffinitySet(h, (UBaseType_t)1 << 1); /* pin to core 1 */
#else
    xTaskCreateStatic(epb_task, "epB", EPB_STACK, NULL, 4, epb_stack, &epb_tcb);
#endif
}
