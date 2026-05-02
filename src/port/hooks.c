#include "FreeRTOS.h"
#include "task.h"
#include "pico/stdlib.h"
#include <stdio.h>

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void)xTask;
    printf("STACK OVERFLOW in task: %s\n", pcTaskName);
    panic("stack overflow");
}

#if configNUMBER_OF_CORES > 1
void vApplicationPassiveIdleHook(void) { /* no-op */ }
#endif
