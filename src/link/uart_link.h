#ifndef UART_LINK_H
#define UART_LINK_H

#include <stdint.h>
#include <stddef.h>
#include "FreeRTOS.h"
#include "stream_buffer.h"
#include "frame_header.h"

typedef enum {
    UART_LINK_0 = 0,
    UART_LINK_1 = 1,
    UART_LINK_COUNT = 2,
} uart_link_id_t;

typedef struct uart_link uart_link_t;

void uart_link_init_all(uint32_t baud);

uart_link_t *uart_link_get(uart_link_id_t id);

/* Async send: copies into TX buffer and kicks DMA, returning before bytes hit the wire.
 * Blocks only if a previous TX on this link is still in flight (back-pressure).
 * Single-producer per link: callers MUST serialize multi-task access to the same link. */
size_t uart_link_send(uart_link_t *link, const uint8_t *data, size_t len);

/* Blocking receive of up to `cap` bytes, with timeout. Returns bytes read. */
size_t uart_link_recv(uart_link_t *link, uint8_t *buf, size_t cap, TickType_t timeout);

typedef struct {
    uint32_t bytes_tx;
    uint32_t bytes_rx;
    uint32_t rx_overruns;
} uart_link_stats_t;

void uart_link_get_stats(uart_link_t *link, uart_link_stats_t *out);

/* Encode a frame and send it. Returns 0 on success, -1 on encode error or buffer cap. */
int uart_link_send_frame(uart_link_t *link, const frame_header_t *h,
                         const uint8_t *payload, size_t payload_len);

/* Receive one complete frame (delimiter-bounded), decode it, populate *h_out, write
 * payload to payload_out. Returns payload length (>=0), -1 CRC, -2 malformed,
 * -3 timeout. */
int uart_link_recv_frame(uart_link_t *link, frame_header_t *h_out,
                         uint8_t *payload_out, size_t payload_cap,
                         TickType_t timeout);

#endif
