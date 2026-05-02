#include "uart_link.h"
#include "hardware/uart.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/gpio.h"
#include "FreeRTOS.h"
#include "stream_buffer.h"
#include "semphr.h"
#include "task.h"
#include "framing.h"
#include <string.h>
#include <stdbool.h>

#define RX_STREAM_SIZE 1024
#define TX_BUF_SIZE     512

struct uart_link {
    uart_inst_t      *uart;
    uint              irq;
    uint              dma_tx_chan;
    uint8_t           tx_buf[TX_BUF_SIZE];
    SemaphoreHandle_t tx_done;
    StaticSemaphore_t tx_done_storage;
    StreamBufferHandle_t rx_stream;
    StaticStreamBuffer_t rx_stream_storage;
    uint8_t           rx_storage[RX_STREAM_SIZE];
    uart_link_stats_t stats;
};

static uart_link_t g_links[UART_LINK_COUNT];

static void rx_isr(uart_link_t *link) {
    BaseType_t hp_woken = pdFALSE;
    while (uart_is_readable(link->uart)) {
        uint8_t b = (uint8_t)uart_getc(link->uart);
        size_t sent = xStreamBufferSendFromISR(link->rx_stream, &b, 1, &hp_woken);
        if (sent == 0) link->stats.rx_overruns++;
        else           link->stats.bytes_rx++;
    }
    portYIELD_FROM_ISR(hp_woken);
}

static void uart0_irq_handler(void) { rx_isr(&g_links[0]); }
static void uart1_irq_handler(void) { rx_isr(&g_links[1]); }

static void dma_irq_handler(void) {
    BaseType_t hp_woken = pdFALSE;
    for (int i = 0; i < UART_LINK_COUNT; i++) {
        uint chan = g_links[i].dma_tx_chan;
        if (dma_irqn_get_channel_status(0, chan)) {
            dma_irqn_acknowledge_channel(0, chan);
            xSemaphoreGiveFromISR(g_links[i].tx_done, &hp_woken);
        }
    }
    portYIELD_FROM_ISR(hp_woken);
}

static void link_init_one(uart_link_t *link, uart_inst_t *u, uint tx_pin, uint rx_pin,
                          uint irq_num, uint dma_chan, uint32_t baud) {
    link->uart = u;
    link->irq = irq_num;
    link->dma_tx_chan = dma_chan;
    memset(&link->stats, 0, sizeof link->stats);

    uart_init(u, baud);
    uart_set_format(u, 8, 1, UART_PARITY_NONE);
    uart_set_fifo_enabled(u, true);
    gpio_set_function(tx_pin, GPIO_FUNC_UART);
    gpio_set_function(rx_pin, GPIO_FUNC_UART);

    link->rx_stream = xStreamBufferCreateStatic(
        RX_STREAM_SIZE, 1, link->rx_storage, &link->rx_stream_storage);
    link->tx_done = xSemaphoreCreateBinaryStatic(&link->tx_done_storage);
    xSemaphoreGive(link->tx_done);

    uart_set_irq_enables(u, true, false);
    irq_set_exclusive_handler(irq_num, (u == uart0) ? uart0_irq_handler : uart1_irq_handler);
    irq_set_enabled(irq_num, true);

    dma_channel_config cfg = dma_channel_get_default_config(dma_chan);
    channel_config_set_transfer_data_size(&cfg, DMA_SIZE_8);
    channel_config_set_dreq(&cfg, uart_get_dreq(u, true));
    channel_config_set_read_increment(&cfg, true);
    channel_config_set_write_increment(&cfg, false);
    dma_channel_configure(dma_chan, &cfg, &uart_get_hw(u)->dr, NULL, 0, false);
    dma_irqn_set_channel_enabled(0, dma_chan, true);
}

void uart_link_init_all(uint32_t baud) {
    dma_channel_claim(0);
    dma_channel_claim(1);
    irq_set_exclusive_handler(DMA_IRQ_0, dma_irq_handler);
    irq_set_enabled(DMA_IRQ_0, true);
    link_init_one(&g_links[0], uart0, 0, 1, UART0_IRQ, 0, baud);
    link_init_one(&g_links[1], uart1, 4, 5, UART1_IRQ, 1, baud);
}

uart_link_t *uart_link_get(uart_link_id_t id) {
    configASSERT(id < UART_LINK_COUNT);
    return &g_links[id];
}

size_t uart_link_send(uart_link_t *link, const uint8_t *data, size_t len) {
    if (len == 0 || len > TX_BUF_SIZE) return 0;
    xSemaphoreTake(link->tx_done, portMAX_DELAY);
    memcpy(link->tx_buf, data, len);
    dma_channel_set_read_addr(link->dma_tx_chan, link->tx_buf, false);
    dma_channel_set_trans_count(link->dma_tx_chan, len, true);
    link->stats.bytes_tx += len;
    return len;
}

size_t uart_link_recv(uart_link_t *link, uint8_t *buf, size_t cap, TickType_t timeout) {
    return xStreamBufferReceive(link->rx_stream, buf, cap, timeout);
}

void uart_link_get_stats(uart_link_t *link, uart_link_stats_t *out) {
    *out = link->stats;
}

#define FRAME_RX_BUF 1600

int uart_link_send_frame(uart_link_t *link, const frame_header_t *h,
                         const uint8_t *payload, size_t payload_len) {
    static uint8_t framed[FRAMING_MAX_FRAME];
    int n = framing_encode(h, payload, payload_len, framed, sizeof framed);
    if (n < 0) return -1;
    return (uart_link_send(link, framed, (size_t)n) == (size_t)n) ? 0 : -1;
}

int uart_link_recv_frame(uart_link_t *link, frame_header_t *h_out,
                         uint8_t *payload_out, size_t payload_cap,
                         TickType_t timeout) {
    static uint8_t rx[FRAME_RX_BUF];
    size_t collected = 0;
    bool seen_nonzero = false;

    /* Skip leading 0x00 bytes; collect bytes until we see a 0x00 after data. */
    TickType_t deadline = xTaskGetTickCount() + timeout;
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        TickType_t remaining = (deadline > now) ? (deadline - now) : 0;
        uint8_t b;
        if (xStreamBufferReceive(link->rx_stream, &b, 1, remaining) != 1) return -3;
        if (!seen_nonzero) {
            if (b == 0) continue;
            seen_nonzero = true;
            if (collected < FRAME_RX_BUF) rx[collected++] = b;
            continue;
        }
        if (b == 0) {
            return framing_decode(rx, collected, h_out, payload_out, payload_cap);
        }
        if (collected < FRAME_RX_BUF) rx[collected++] = b;
        else return -2;
    }
}
