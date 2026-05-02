#include "FreeRTOS.h"
#include "task.h"
#include "pico/stdlib.h"
#include "link/uart_link.h"
#include <stdio.h>
#include <string.h>

#ifndef PICO_DEFAULT_LED_PIN
#error "This board has no default LED pin"
#endif

static StaticTask_t blink_tcb;   static StackType_t blink_stack[configMINIMAL_STACK_SIZE];
static StaticTask_t smoke_tcb;   static StackType_t smoke_stack[1024];

static void blink_task(void *arg) {
    (void)arg;
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    for (;;) {
        gpio_put(PICO_DEFAULT_LED_PIN, 1);
        vTaskDelay(pdMS_TO_TICKS(500));
        gpio_put(PICO_DEFAULT_LED_PIN, 0);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

static void smoke_task(void *arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(2000)); /* let USB CDC enumerate */
    printf("UART smoke test starting\n");
    uart_link_init_all(115200);

    uart_link_t *a = uart_link_get(UART_LINK_0);
    uart_link_t *b = uart_link_get(UART_LINK_1);

    const char msg[] = "PING-A-TO-B";
    uart_link_send(a, (const uint8_t *)msg, sizeof msg - 1);

    uint8_t buf[32] = {0};
    size_t got = uart_link_recv(b, buf, sizeof buf - 1, pdMS_TO_TICKS(500));
    printf("UART1 received %u bytes: '%.*s'\n", (unsigned)got, (int)got, buf);

    const char msg2[] = "PONG-B-TO-A";
    uart_link_send(b, (const uint8_t *)msg2, sizeof msg2 - 1);
    memset(buf, 0, sizeof buf);
    got = uart_link_recv(a, buf, sizeof buf - 1, pdMS_TO_TICKS(500));
    printf("UART0 received %u bytes: '%.*s'\n", (unsigned)got, (int)got, buf);

    uart_link_stats_t sa, sb;
    uart_link_get_stats(a, &sa);
    uart_link_get_stats(b, &sb);
    printf("UART0 tx=%u rx=%u over=%u\n", (unsigned)sa.bytes_tx, (unsigned)sa.bytes_rx, (unsigned)sa.rx_overruns);
    printf("UART1 tx=%u rx=%u over=%u\n", (unsigned)sb.bytes_tx, (unsigned)sb.bytes_rx, (unsigned)sb.rx_overruns);
    printf("SELFCHECK %s\n", (sa.bytes_rx == 11 && sb.bytes_rx == 11) ? "OK" : "FAIL");
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
}

int main(void) {
    stdio_init_all();
    xTaskCreateStatic(blink_task, "blink", configMINIMAL_STACK_SIZE, NULL, 2, blink_stack, &blink_tcb);
    xTaskCreateStatic(smoke_task, "smoke", 1024, NULL, 3, smoke_stack, &smoke_tcb);
    vTaskStartScheduler();
    for (;;) { }
}
