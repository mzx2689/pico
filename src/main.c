#include "FreeRTOS.h"
#include "task.h"
#include "pico/stdlib.h"
#include <stdio.h>

#ifndef PICO_DEFAULT_LED_PIN
#error "This board has no default LED pin"
#endif

static StaticTask_t blink_tcb;
static StackType_t  blink_stack[configMINIMAL_STACK_SIZE];

static void blink_task(void *arg) {
    (void)arg;
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    for (;;) {
        gpio_put(PICO_DEFAULT_LED_PIN, 1);
        vTaskDelay(pdMS_TO_TICKS(250));
        gpio_put(PICO_DEFAULT_LED_PIN, 0);
        vTaskDelay(pdMS_TO_TICKS(250));
        printf("blink @ core=%u tick=%u\n",
               (unsigned)portGET_CORE_ID(),
               (unsigned)xTaskGetTickCount());
    }
}

int main(void) {
    stdio_init_all();
    xTaskCreateStatic(blink_task, "blink", configMINIMAL_STACK_SIZE,
                      NULL, 2, blink_stack, &blink_tcb);
    vTaskStartScheduler();
    for (;;) { }
}
