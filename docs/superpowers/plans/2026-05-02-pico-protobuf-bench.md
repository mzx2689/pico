# Pico 2 Protobuf vs Custom-Struct UART Benchmark — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a reproducible firmware on the Raspberry Pi Pico 2 (RP2350) that benchmarks nanopb-encoded protobuf messages against packed C structs over UART, in both single-core and dual-core (FreeRTOS SMP) builds, emitting CSV results over USB CDC.

**Architecture:** Single Pico 2 with UART0↔UART1 cross-wired. Two logical endpoints A and B share the chip and exchange frames over a shared COBS+CRC16 framing layer; only the payload format (nanopb vs packed struct) differs between runs. Two CMake targets (`pico_bench_1core`, `pico_bench_2core`) build from the same sources with `configNUMBER_OF_CORES` toggled. Codecs are also compiled as a native macOS host target with `ctest` unit tests.

**Tech Stack:** Raspberry Pi Pico SDK 2.2.0, FreeRTOS-Kernel (RP2350 ARM NTZ port, static allocation), nanopb (vendored as submodule), CMake ≥ 3.27, arm-none-eabi-gcc 15_2_Rel1, CRC16-CCITT (software, table-driven), COBS framing.

**Reference spec:** [docs/superpowers/specs/2026-05-02-pico-protobuf-bench-design.md](../specs/2026-05-02-pico-protobuf-bench-design.md)

**Conventions for this plan:**
- Every task ends with a `git commit` step. Granular commits per task are a project rule.
- Host tests (TDD) are used for codec / framing code that runs identically on macOS and the Pico.
- For hardware-only code (UART driver, DMA, FreeRTOS bring-up), we use build → flash → observe-output as the verification step.
- Pin assignments: UART0 = GP0 (TX) / GP1 (RX), UART1 = GP4 (TX) / GP5 (RX). Cross-wire: jumper GP0→GP5 and GP4→GP1.
- DMA channels: 0 = UART0 TX, 1 = UART1 TX. UART RX uses interrupts (PL011 RX FIFO is small but per-byte IRQ is fine at our baud rates).

---

## File structure

```
CMakeLists.txt                      # root, modified
pico_sdk_import.cmake               # existing, untouched
FreeRTOS_Kernel_import.cmake        # new, copied from pico-examples
.gitmodules                         # new
third_party/
  FreeRTOS-Kernel/                  # submodule
  nanopb/                           # submodule
src/
  main.c                            # rewritten: FreeRTOS bring-up, task creation
  port/
    FreeRTOSConfig.h                # new
    hooks.c                         # new (stack overflow / malloc-failed / idle)
  link/
    frame_header.h                  # new (struct + LE helpers)
    framing.h                       # new
    framing.c                       # new (COBS encode/decode + CRC16)
    uart_link.h                     # new
    uart_link.c                     # new (DMA TX, IRQ RX → StreamBuffer)
  msg/
    msg_dispatch.h                  # new (function-pointer table)
    msg_dispatch.c                  # new
    custom/
      msg_custom.h                  # new (packed structs)
      msg_custom.c                  # new (codecs)
    proto/
      messages.proto                # new
      messages.options              # new (nanopb static sizing)
      msg_proto.h                   # new
      msg_proto.c                   # new (wraps generated pb_encode/decode)
  bench/
    bench_timing.h                  # new (DWT cycle counter, time_us, stats)
    bench_timing.c                  # new
    bench_micro.h                   # new
    bench_micro.c                   # new (critical-section microbench)
    bench_runner.h                  # new
    bench_runner.c                  # new (system regimes, CSV output)
  app/
    endpoint_a.h                    # new
    endpoint_a.c                    # new
    endpoint_b.h                    # new
    endpoint_b.c                    # new
    blob_source.h                   # new
    blob_source.c                   # new (xorshift PRNG)
host/
  CMakeLists.txt                    # new, native build
  test_cobs.c                       # new
  test_crc16.c                      # new
  test_framing_roundtrip.c          # new
  unity.c / unity.h                 # vendored test harness (single header)
docs/superpowers/
  specs/2026-05-02-pico-protobuf-bench-design.md  # existing
  plans/2026-05-02-pico-protobuf-bench.md         # this file
```

---

## Milestone 1 — CMake skeleton + FreeRTOS bring-up + LED blink from a task

Goal: both `pico_bench_1core` and `pico_bench_2core` targets build, flash, and blink the on-board LED from a FreeRTOS task. This proves the toolchain, FreeRTOS port, and dual-core SMP scheduler work.

### Task 1.1: Add FreeRTOS-Kernel and nanopb as git submodules

**Files:**
- Create: `.gitmodules`
- Create: `third_party/FreeRTOS-Kernel/` (submodule)
- Create: `third_party/nanopb/` (submodule)

- [ ] **Step 1: Add FreeRTOS-Kernel submodule**

```bash
cd /Users/evie/f/10/embedded/pico
git submodule add https://github.com/FreeRTOS/FreeRTOS-Kernel.git third_party/FreeRTOS-Kernel
cd third_party/FreeRTOS-Kernel
git checkout V11.1.0
cd ../..
```

- [ ] **Step 2: Add nanopb submodule**

```bash
git submodule add https://github.com/nanopb/nanopb.git third_party/nanopb
cd third_party/nanopb
git checkout 0.4.9
cd ../..
```

- [ ] **Step 3: Verify submodules**

Run: `git submodule status`
Expected: two lines, both with valid SHAs (no `-` prefix), referencing the tags above.

- [ ] **Step 4: Commit**

```bash
git add .gitmodules third_party/FreeRTOS-Kernel third_party/nanopb
git commit -m "build: add FreeRTOS-Kernel and nanopb as submodules"
```

### Task 1.2: Copy FreeRTOS_Kernel_import.cmake from pico-examples

**Files:**
- Create: `FreeRTOS_Kernel_import.cmake` (copy from pico-examples)

- [ ] **Step 1: Copy the import file**

```bash
cp ~/pico/pico-examples/freertos/FreeRTOS_Kernel_import.cmake /Users/evie/f/10/embedded/pico/FreeRTOS_Kernel_import.cmake
```

- [ ] **Step 2: Commit**

```bash
git add FreeRTOS_Kernel_import.cmake
git commit -m "build: vendor FreeRTOS_Kernel_import.cmake from pico-examples"
```

### Task 1.3: Create FreeRTOSConfig.h (SMP-aware, static alloc)

**Files:**
- Create: `src/port/FreeRTOSConfig.h`

- [ ] **Step 1: Write FreeRTOSConfig.h**

```c
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include "pico/cyw43_arch.h"

#define configUSE_PREEMPTION                    1
#define configUSE_TIME_SLICING                  1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0
#define configUSE_TICKLESS_IDLE                 0
#define configCPU_CLOCK_HZ                      150000000
#define configTICK_RATE_HZ                      1000
#define configMAX_PRIORITIES                    8
#define configMINIMAL_STACK_SIZE                256
#define configMAX_TASK_NAME_LEN                 16
#define configUSE_16_BIT_TICKS                  0
#define configIDLE_SHOULD_YIELD                 1
#define configUSE_TASK_NOTIFICATIONS            1
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             0
#define configUSE_COUNTING_SEMAPHORES           1
#define configQUEUE_REGISTRY_SIZE               8
#define configUSE_QUEUE_SETS                    0
#define configUSE_TIME_SLICING                  1
#define configENABLE_BACKWARD_COMPATIBILITY     0
#define configNUM_THREAD_LOCAL_STORAGE_POINTERS 0
#define configSTACK_DEPTH_TYPE                  uint32_t
#define configMESSAGE_BUFFER_LENGTH_TYPE        size_t

#define configSUPPORT_STATIC_ALLOCATION 1
#define configSUPPORT_DYNAMIC_ALLOCATION 0

#define configCHECK_FOR_STACK_OVERFLOW          2
#define configUSE_MALLOC_FAILED_HOOK            0
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configUSE_DAEMON_TASK_STARTUP_HOOK      0

#define configUSE_TRACE_FACILITY                1
#define configGENERATE_RUN_TIME_STATS           0

#define configUSE_CO_ROUTINES 0

#define configUSE_TIMERS                        1
#define configTIMER_TASK_PRIORITY               5
#define configTIMER_QUEUE_LENGTH                10
#define configTIMER_TASK_STACK_DEPTH            512

#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskDelete                     1
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_vTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_xQueueGetMutexHolder            1

/* SMP scheduling — overridden per-target via -DconfigNUMBER_OF_CORES=1 */
#ifndef configNUMBER_OF_CORES
#define configNUMBER_OF_CORES 2
#endif
#define configTICK_CORE                         0
#define configRUN_MULTIPLE_PRIORITIES           1
#define configUSE_CORE_AFFINITY                 1

#define configKERNEL_INTERRUPT_PRIORITY         (255)
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    (16 << 4)

#endif /* FREERTOS_CONFIG_H */
```

- [ ] **Step 2: Commit**

```bash
git add src/port/FreeRTOSConfig.h
git commit -m "port: add FreeRTOSConfig.h (SMP-aware, static allocation)"
```

### Task 1.4: Add FreeRTOS hooks (stack overflow handler)

**Files:**
- Create: `src/port/hooks.c`

- [ ] **Step 1: Write hooks.c**

```c
#include "FreeRTOS.h"
#include "task.h"
#include "pico/stdlib.h"
#include <stdio.h>

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void)xTask;
    printf("STACK OVERFLOW in task: %s\n", pcTaskName);
    panic("stack overflow");
}

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t **ppxIdleTaskStackBuffer,
                                   uint32_t *pulIdleTaskStackSize) {
    static StaticTask_t xIdleTaskTCB;
    static StackType_t  uxIdleTaskStack[configMINIMAL_STACK_SIZE];
    *ppxIdleTaskTCBBuffer = &xIdleTaskTCB;
    *ppxIdleTaskStackBuffer = uxIdleTaskStack;
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
                                    StackType_t **ppxTimerTaskStackBuffer,
                                    uint32_t *pulTimerTaskStackSize) {
    static StaticTask_t xTimerTaskTCB;
    static StackType_t  uxTimerTaskStack[configTIMER_TASK_STACK_DEPTH];
    *ppxTimerTaskTCBBuffer = &xTimerTaskTCB;
    *ppxTimerTaskStackBuffer = uxTimerTaskStack;
    *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
}

#if configNUMBER_OF_CORES > 1
void vApplicationPassiveIdleHook(void) { /* no-op */ }

void vApplicationGetPassiveIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                          StackType_t **ppxIdleTaskStackBuffer,
                                          uint32_t *pulIdleTaskStackSize,
                                          BaseType_t xCoreID) {
    static StaticTask_t xPassiveIdleTaskTCB[configNUMBER_OF_CORES - 1];
    static StackType_t  uxPassiveIdleTaskStack[configNUMBER_OF_CORES - 1][configMINIMAL_STACK_SIZE];
    *ppxIdleTaskTCBBuffer = &xPassiveIdleTaskTCB[xCoreID - 1];
    *ppxIdleTaskStackBuffer = uxPassiveIdleTaskStack[xCoreID - 1];
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}
#endif
```

- [ ] **Step 2: Commit**

```bash
git add src/port/hooks.c
git commit -m "port: add FreeRTOS static-allocation hooks and stack-overflow handler"
```

### Task 1.5: Rewrite main.c to start a FreeRTOS task that blinks the LED

**Files:**
- Modify: `src/main.c`

- [ ] **Step 1: Replace main.c**

```c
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
```

- [ ] **Step 2: Commit (build comes after CMakeLists update)**

```bash
git add src/main.c
git commit -m "app: replace blink with FreeRTOS blink task"
```

### Task 1.6: Update root CMakeLists.txt for two FreeRTOS targets

**Files:**
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Replace CMakeLists.txt body (keep the Pico VS Code header)**

```cmake
# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.2.0)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.2.0-a4)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
cmake_minimum_required(VERSION 3.27)

set(PICO_BOARD "pico2")
set(PICO_PLATFORM "rp2350")

# FreeRTOS path: prefer vendored submodule
set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/third_party/FreeRTOS-Kernel)

include(pico_sdk_import.cmake)
include(FreeRTOS_Kernel_import.cmake)

project(pico_bench C CXX ASM)

pico_sdk_init()

set(BENCH_SOURCES
    src/main.c
    src/port/hooks.c
)

set(BENCH_INCLUDE_DIRS
    src
    src/port
)

# ---- Single-core target ----
add_executable(pico_bench_1core ${BENCH_SOURCES})
target_include_directories(pico_bench_1core PRIVATE ${BENCH_INCLUDE_DIRS})
target_compile_definitions(pico_bench_1core PRIVATE configNUMBER_OF_CORES=1)
target_link_libraries(pico_bench_1core PRIVATE
    pico_stdlib
    FreeRTOS-Kernel-Static
)
pico_enable_stdio_usb(pico_bench_1core 1)
pico_enable_stdio_uart(pico_bench_1core 0)
pico_add_extra_outputs(pico_bench_1core)

# ---- Dual-core (SMP) target ----
add_executable(pico_bench_2core ${BENCH_SOURCES})
target_include_directories(pico_bench_2core PRIVATE ${BENCH_INCLUDE_DIRS})
target_compile_definitions(pico_bench_2core PRIVATE configNUMBER_OF_CORES=2)
target_link_libraries(pico_bench_2core PRIVATE
    pico_stdlib
    FreeRTOS-Kernel-Static
)
pico_enable_stdio_usb(pico_bench_2core 1)
pico_enable_stdio_uart(pico_bench_2core 0)
pico_add_extra_outputs(pico_bench_2core)
```

- [ ] **Step 2: Configure CMake**

```bash
cd /Users/evie/f/10/embedded/pico
rm -rf build && mkdir build
cmake -S . -B build -DPICO_SDK_PATH=$HOME/.pico-sdk/sdk/2.2.0
```

Expected: configures both targets, no errors.

- [ ] **Step 3: Build both targets**

```bash
cmake --build build --target pico_bench_1core pico_bench_2core -j 8
```

Expected: produces `build/pico_bench_1core.uf2` and `build/pico_bench_2core.uf2`.

- [ ] **Step 4: Smoke flash test (manual)**

Hold BOOTSEL on the Pico 2, plug in USB, drag `build/pico_bench_2core.uf2` to the mounted drive. Open `screen /dev/tty.usbmodem* 115200` (or VS Code's serial monitor). Expected: LED blinks at ~2 Hz; serial prints `blink @ core=0 tick=...` and `blink @ core=1 tick=...` interleaved (in the dual-core build the task migrates).

- [ ] **Step 5: Commit**

```bash
git add CMakeLists.txt
git commit -m "build: add pico_bench_1core and pico_bench_2core targets with FreeRTOS"
```

---

## Milestone 2 — UART link layer (DMA TX, IRQ RX, on-chip smoke test)

Goal: a `uart_link` driver that exposes `uart_link_send_bytes()` and `uart_link_recv_bytes()` per UART. UART0 talks to UART1 via the cross-wired loopback; smoke test sends a known string from UART0 and prints what arrives on UART1.

### Task 2.1: Define uart_link.h public API

**Files:**
- Create: `src/link/uart_link.h`

- [ ] **Step 1: Write the header**

```c
#ifndef UART_LINK_H
#define UART_LINK_H

#include <stdint.h>
#include <stddef.h>
#include "FreeRTOS.h"
#include "stream_buffer.h"

typedef enum {
    UART_LINK_0 = 0,
    UART_LINK_1 = 1,
    UART_LINK_COUNT = 2,
} uart_link_id_t;

typedef struct uart_link uart_link_t;

void uart_link_init_all(uint32_t baud);

uart_link_t *uart_link_get(uart_link_id_t id);

/* Blocking send. Returns bytes written (== len on success). */
size_t uart_link_send(uart_link_t *link, const uint8_t *data, size_t len);

/* Blocking receive of up to `cap` bytes, with timeout. Returns bytes read. */
size_t uart_link_recv(uart_link_t *link, uint8_t *buf, size_t cap, TickType_t timeout);

/* Counters for diagnostics. */
typedef struct {
    uint32_t bytes_tx;
    uint32_t bytes_rx;
    uint32_t rx_overruns;
} uart_link_stats_t;

void uart_link_get_stats(uart_link_t *link, uart_link_stats_t *out);

#endif
```

- [ ] **Step 2: Commit**

```bash
git add src/link/uart_link.h
git commit -m "link: declare uart_link public API"
```

### Task 2.2: Implement uart_link.c (DMA TX, IRQ RX)

**Files:**
- Create: `src/link/uart_link.c`

- [ ] **Step 1: Write the driver**

```c
#include "uart_link.h"
#include "hardware/uart.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/gpio.h"
#include "FreeRTOS.h"
#include "stream_buffer.h"
#include "semphr.h"
#include <string.h>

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
    irq_set_exclusive_handler(DMA_IRQ_0, dma_irq_handler);
    irq_set_enabled(DMA_IRQ_0, true);
    link_init_one(&g_links[0], uart0, 0, 1, UART0_IRQ, 0, baud);
    link_init_one(&g_links[1], uart1, 4, 5, UART1_IRQ, 1, baud);
}

uart_link_t *uart_link_get(uart_link_id_t id) {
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
```

- [ ] **Step 2: Add uart_link.c to BENCH_SOURCES in CMakeLists.txt**

Edit `CMakeLists.txt`, change:
```cmake
set(BENCH_SOURCES
    src/main.c
    src/port/hooks.c
)
```
to:
```cmake
set(BENCH_SOURCES
    src/main.c
    src/port/hooks.c
    src/link/uart_link.c
)
```

And link the additional pico SDK libraries on both targets:
```cmake
target_link_libraries(pico_bench_1core PRIVATE
    pico_stdlib
    hardware_uart
    hardware_dma
    hardware_irq
    FreeRTOS-Kernel-Static
)
```
(same for `pico_bench_2core`).

- [ ] **Step 3: Build to verify it compiles**

```bash
cmake --build build --target pico_bench_1core pico_bench_2core -j 8
```

Expected: clean build.

- [ ] **Step 4: Commit**

```bash
git add src/link/uart_link.c CMakeLists.txt
git commit -m "link: implement uart_link with DMA TX and IRQ RX (FreeRTOS StreamBuffer)"
```

### Task 2.3: Add a UART smoke test to main.c

**Files:**
- Modify: `src/main.c`

- [ ] **Step 1: Add smoke task that exercises both UARTs**

Replace `src/main.c` with:

```c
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
```

- [ ] **Step 2: Build, flash, observe**

```bash
cmake --build build --target pico_bench_2core -j 8
```

Wire the two UARTs: jumper GP0 (pin 1) to GP5 (pin 7), and GP4 (pin 6) to GP1 (pin 2). Hold BOOTSEL, plug in USB, drop `build/pico_bench_2core.uf2`. Open USB CDC serial.

Expected output:
```
UART smoke test starting
UART1 received 11 bytes: 'PING-A-TO-B'
UART0 received 11 bytes: 'PONG-B-TO-A'
UART0 tx=11 rx=11 over=0
UART1 tx=11 rx=11 over=0
SELFCHECK OK
```

If `SELFCHECK FAIL`: re-check the jumper wires. GP pin numbers are SoC GPIO numbers (board pins 1, 2, 6, 7 on a Pico 2 — verify against the board pinout).

- [ ] **Step 3: Commit**

```bash
git add src/main.c
git commit -m "app: add UART loopback smoke test exchanging PING/PONG between UART0 and UART1"
```

---

## Milestone 3 — COBS + CRC16 framing layer with host unit tests

Goal: pure-C `framing.c` that encodes a `frame_header || payload` into a COBS-framed buffer with CRC16-CCITT, and decodes the inverse. Compile and test on macOS (no Pico flash needed) using a vendored Unity test framework.

### Task 3.1: Vendor Unity (single-header test framework)

**Files:**
- Create: `host/unity.h`
- Create: `host/unity.c`
- Create: `host/unity_internals.h`

- [ ] **Step 1: Download Unity v2.6.0**

```bash
cd /Users/evie/f/10/embedded/pico/host
curl -L -o unity.h          https://raw.githubusercontent.com/ThrowTheSwitch/Unity/v2.6.0/src/unity.h
curl -L -o unity.c          https://raw.githubusercontent.com/ThrowTheSwitch/Unity/v2.6.0/src/unity.c
curl -L -o unity_internals.h https://raw.githubusercontent.com/ThrowTheSwitch/Unity/v2.6.0/src/unity_internals.h
```

- [ ] **Step 2: Verify download**

```bash
ls -la host/unity*.{h,c}
```

Expected: three files, non-empty.

- [ ] **Step 3: Commit**

```bash
git add host/unity.h host/unity.c host/unity_internals.h
git commit -m "test: vendor Unity v2.6.0 test framework"
```

### Task 3.2: Define frame_header.h

**Files:**
- Create: `src/link/frame_header.h`

- [ ] **Step 1: Write the header**

```c
#ifndef FRAME_HEADER_H
#define FRAME_HEADER_H

#include <stdint.h>
#include <stddef.h>

#define FRAME_HEADER_SIZE  8
#define FRAME_FLAG_PROTOBUF 0x01

typedef struct {
    uint8_t  msg_type;
    uint8_t  flags;
    uint16_t msg_id;
    uint16_t seq;
    uint16_t payload_len;
} frame_header_t;

static inline void frame_header_pack(const frame_header_t *h, uint8_t out[FRAME_HEADER_SIZE]) {
    out[0] = h->msg_type;
    out[1] = h->flags;
    out[2] = (uint8_t)(h->msg_id);
    out[3] = (uint8_t)(h->msg_id >> 8);
    out[4] = (uint8_t)(h->seq);
    out[5] = (uint8_t)(h->seq >> 8);
    out[6] = (uint8_t)(h->payload_len);
    out[7] = (uint8_t)(h->payload_len >> 8);
}

static inline void frame_header_unpack(const uint8_t in[FRAME_HEADER_SIZE], frame_header_t *h) {
    h->msg_type    = in[0];
    h->flags       = in[1];
    h->msg_id      = (uint16_t)in[2] | ((uint16_t)in[3] << 8);
    h->seq         = (uint16_t)in[4] | ((uint16_t)in[5] << 8);
    h->payload_len = (uint16_t)in[6] | ((uint16_t)in[7] << 8);
}

#endif
```

- [ ] **Step 2: Commit**

```bash
git add src/link/frame_header.h
git commit -m "link: add frame_header struct with little-endian pack/unpack"
```

### Task 3.3: Write framing.h public API

**Files:**
- Create: `src/link/framing.h`

- [ ] **Step 1: Write the header**

```c
#ifndef FRAMING_H
#define FRAMING_H

#include <stdint.h>
#include <stddef.h>
#include "frame_header.h"

#define FRAMING_MAX_PAYLOAD 512
/* Worst-case COBS overhead is ceil(N/254)+1; +2 for delimiters; +2 for CRC. */
#define FRAMING_MAX_FRAME   (FRAME_HEADER_SIZE + FRAMING_MAX_PAYLOAD + 2 + ((FRAME_HEADER_SIZE + FRAMING_MAX_PAYLOAD + 2) / 254 + 3))

/* Encode header || payload || CRC16 into a COBS-framed buffer (with leading and trailing 0x00).
 * Returns total bytes written to `out`, or -1 on overflow. */
int framing_encode(const frame_header_t *h,
                   const uint8_t *payload, size_t payload_len,
                   uint8_t *out, size_t out_cap);

/* Decode a COBS-framed buffer (delimiters stripped or included, both fine — function
 * scans for boundaries). Verifies CRC16. On success: fills *h_out, copies payload to
 * `payload_out`, returns payload length; on failure returns -1 (CRC) or -2 (malformed). */
int framing_decode(const uint8_t *frame, size_t frame_len,
                   frame_header_t *h_out,
                   uint8_t *payload_out, size_t payload_cap);

uint16_t framing_crc16_ccitt(const uint8_t *data, size_t len);

#endif
```

- [ ] **Step 2: Commit**

```bash
git add src/link/framing.h
git commit -m "link: declare framing public API (COBS + CRC16)"
```

### Task 3.4: Write the failing CRC16 test

**Files:**
- Create: `host/test_crc16.c`

- [ ] **Step 1: Write test_crc16.c**

```c
#include "unity.h"
#include "../src/link/framing.h"
#include <string.h>

void setUp(void) {}
void tearDown(void) {}

void test_crc16_ccitt_known_vector_123456789(void) {
    /* CRC16-CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflect, no xor-out. */
    uint8_t data[] = "123456789";
    uint16_t crc = framing_crc16_ccitt(data, 9);
    TEST_ASSERT_EQUAL_HEX16(0x29B1, crc);
}

void test_crc16_ccitt_empty_buffer(void) {
    uint16_t crc = framing_crc16_ccitt((const uint8_t *)"", 0);
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, crc);
}

void test_crc16_ccitt_single_zero(void) {
    uint8_t z = 0x00;
    uint16_t crc = framing_crc16_ccitt(&z, 1);
    TEST_ASSERT_EQUAL_HEX16(0xE1F0, crc);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_crc16_ccitt_known_vector_123456789);
    RUN_TEST(test_crc16_ccitt_empty_buffer);
    RUN_TEST(test_crc16_ccitt_single_zero);
    return UNITY_END();
}
```

- [ ] **Step 2: Commit**

```bash
git add host/test_crc16.c
git commit -m "test: add failing CRC16-CCITT unit tests with known vectors"
```

### Task 3.5: Implement framing.c (CRC16, COBS encode/decode)

**Files:**
- Create: `src/link/framing.c`

- [ ] **Step 1: Write framing.c**

```c
#include "framing.h"
#include <string.h>

uint16_t framing_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* COBS encode: input length N produces output length N + ceil(N/254) + 1 (no delimiters). */
static int cobs_encode(const uint8_t *src, size_t n, uint8_t *dst, size_t dst_cap) {
    if (dst_cap < n + n / 254 + 2) return -1;
    size_t code_idx = 0, dst_idx = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < n; i++) {
        if (src[i] == 0) {
            dst[code_idx] = code;
            code_idx = dst_idx++;
            code = 1;
        } else {
            dst[dst_idx++] = src[i];
            code++;
            if (code == 0xFF) {
                dst[code_idx] = code;
                code_idx = dst_idx++;
                code = 1;
            }
        }
    }
    dst[code_idx] = code;
    return (int)dst_idx;
}

/* COBS decode: scans up to first 0x00 (or end of buffer). Writes raw bytes to dst.
 * Returns decoded length or -1 on malformed input. */
static int cobs_decode(const uint8_t *src, size_t n, uint8_t *dst, size_t dst_cap) {
    size_t s = 0, d = 0;
    while (s < n) {
        uint8_t code = src[s++];
        if (code == 0) break;
        for (uint8_t i = 1; i < code; i++) {
            if (s >= n) return -1;
            if (d >= dst_cap) return -1;
            dst[d++] = src[s++];
        }
        if (code < 0xFF && s < n) {
            if (d >= dst_cap) return -1;
            dst[d++] = 0;
        }
    }
    /* Trailing zero byte (added per block) was for "next block starts here" — for the
     * last block we appended one too many, so trim. */
    if (d > 0 && dst[d - 1] == 0) d--;
    return (int)d;
}

int framing_encode(const frame_header_t *h,
                   const uint8_t *payload, size_t payload_len,
                   uint8_t *out, size_t out_cap) {
    if (payload_len > FRAMING_MAX_PAYLOAD) return -1;
    uint8_t inner[FRAME_HEADER_SIZE + FRAMING_MAX_PAYLOAD + 2];
    frame_header_t hh = *h;
    hh.payload_len = (uint16_t)payload_len;
    frame_header_pack(&hh, inner);
    if (payload_len) memcpy(inner + FRAME_HEADER_SIZE, payload, payload_len);
    uint16_t crc = framing_crc16_ccitt(inner, FRAME_HEADER_SIZE + payload_len);
    inner[FRAME_HEADER_SIZE + payload_len + 0] = (uint8_t)crc;
    inner[FRAME_HEADER_SIZE + payload_len + 1] = (uint8_t)(crc >> 8);

    if (out_cap < 1) return -1;
    out[0] = 0x00;
    int enc = cobs_encode(inner, FRAME_HEADER_SIZE + payload_len + 2, out + 1, out_cap - 2);
    if (enc < 0) return -1;
    out[1 + enc] = 0x00;
    return 1 + enc + 1;
}

int framing_decode(const uint8_t *frame, size_t frame_len,
                   frame_header_t *h_out,
                   uint8_t *payload_out, size_t payload_cap) {
    /* Skip leading 0x00s and find body. */
    size_t s = 0;
    while (s < frame_len && frame[s] == 0) s++;
    size_t e = s;
    while (e < frame_len && frame[e] != 0) e++;
    if (e - s < FRAME_HEADER_SIZE + 2) return -2;

    uint8_t inner[FRAME_HEADER_SIZE + FRAMING_MAX_PAYLOAD + 2];
    int dec = cobs_decode(frame + s, e - s, inner, sizeof inner);
    if (dec < 0) return -2;
    if ((size_t)dec < FRAME_HEADER_SIZE + 2) return -2;

    frame_header_unpack(inner, h_out);
    if ((size_t)dec != FRAME_HEADER_SIZE + h_out->payload_len + 2) return -2;
    if (h_out->payload_len > payload_cap) return -2;

    uint16_t want = (uint16_t)inner[FRAME_HEADER_SIZE + h_out->payload_len]
                  | ((uint16_t)inner[FRAME_HEADER_SIZE + h_out->payload_len + 1] << 8);
    uint16_t got  = framing_crc16_ccitt(inner, FRAME_HEADER_SIZE + h_out->payload_len);
    if (got != want) return -1;

    if (h_out->payload_len) memcpy(payload_out, inner + FRAME_HEADER_SIZE, h_out->payload_len);
    return (int)h_out->payload_len;
}
```

- [ ] **Step 2: Commit**

```bash
git add src/link/framing.c
git commit -m "link: implement COBS framing and CRC16-CCITT"
```

### Task 3.6: Add host CMakeLists.txt and run CRC tests

**Files:**
- Create: `host/CMakeLists.txt`

- [ ] **Step 1: Write host CMake**

```cmake
cmake_minimum_required(VERSION 3.20)
project(pico_bench_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

include_directories(
    ${CMAKE_CURRENT_LIST_DIR}
    ${CMAKE_CURRENT_LIST_DIR}/../src
    ${CMAKE_CURRENT_LIST_DIR}/../src/link
)

add_library(framing_lib STATIC
    ../src/link/framing.c
)

enable_testing()

add_executable(test_crc16 test_crc16.c unity.c)
target_link_libraries(test_crc16 PRIVATE framing_lib)
add_test(NAME test_crc16 COMMAND test_crc16)
```

- [ ] **Step 2: Configure and run host tests**

```bash
cd /Users/evie/f/10/embedded/pico
cmake -S host -B host-build
cmake --build host-build -j 8
ctest --test-dir host-build --output-on-failure
```

Expected: `100% tests passed, 0 tests failed out of 1`. The crc16 test should report 3 passing tests internally.

- [ ] **Step 3: Commit**

```bash
git add host/CMakeLists.txt
git commit -m "test: add host CMake build with passing CRC16 unit tests"
```

### Task 3.7: Add COBS round-trip tests

**Files:**
- Create: `host/test_cobs.c`
- Modify: `host/CMakeLists.txt`

- [ ] **Step 1: Write test_cobs.c**

```c
#include "unity.h"
#include "../src/link/framing.h"
#include "../src/link/frame_header.h"
#include <string.h>
#include <stdlib.h>

void setUp(void) {}
void tearDown(void) {}

static void roundtrip(const frame_header_t *h, const uint8_t *payload, size_t len) {
    uint8_t framed[FRAMING_MAX_FRAME];
    int n = framing_encode(h, payload, len, framed, sizeof framed);
    TEST_ASSERT_GREATER_THAN(0, n);

    /* Frame must start and end with 0x00. */
    TEST_ASSERT_EQUAL_HEX8(0x00, framed[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, framed[n - 1]);

    /* Body must contain no zero bytes. */
    for (int i = 1; i < n - 1; i++) TEST_ASSERT_NOT_EQUAL(0, framed[i]);

    frame_header_t h2;
    uint8_t out_payload[FRAMING_MAX_PAYLOAD];
    int dec = framing_decode(framed, n, &h2, out_payload, sizeof out_payload);
    TEST_ASSERT_EQUAL_INT((int)len, dec);
    TEST_ASSERT_EQUAL_UINT8(h->msg_type, h2.msg_type);
    TEST_ASSERT_EQUAL_UINT8(h->flags, h2.flags);
    TEST_ASSERT_EQUAL_UINT16(h->msg_id, h2.msg_id);
    TEST_ASSERT_EQUAL_UINT16(h->seq, h2.seq);
    TEST_ASSERT_EQUAL_UINT16((uint16_t)len, h2.payload_len);
    if (len) TEST_ASSERT_EQUAL_MEMORY(payload, out_payload, len);
}

void test_empty_payload(void) {
    frame_header_t h = {.msg_type = 0x10, .flags = 0, .msg_id = 1, .seq = 0};
    roundtrip(&h, NULL, 0);
}

void test_all_zero_payload(void) {
    frame_header_t h = {.msg_type = 0x01, .flags = 0, .msg_id = 2, .seq = 1};
    uint8_t p[64] = {0};
    roundtrip(&h, p, sizeof p);
}

void test_all_nonzero_payload(void) {
    frame_header_t h = {.msg_type = 0x01, .flags = 1, .msg_id = 3, .seq = 2};
    uint8_t p[64];
    for (size_t i = 0; i < sizeof p; i++) p[i] = (uint8_t)(i + 1);
    roundtrip(&h, p, sizeof p);
}

void test_254_byte_boundary(void) {
    frame_header_t h = {.msg_type = 0x40, .flags = 0, .msg_id = 4, .seq = 3};
    uint8_t p[254];
    for (size_t i = 0; i < sizeof p; i++) p[i] = (uint8_t)(i + 1);
    roundtrip(&h, p, sizeof p);
}

void test_random_fuzz(void) {
    srand(0xC0FFEE);
    for (int trial = 0; trial < 200; trial++) {
        size_t len = (size_t)(rand() % FRAMING_MAX_PAYLOAD);
        uint8_t p[FRAMING_MAX_PAYLOAD];
        for (size_t i = 0; i < len; i++) p[i] = (uint8_t)rand();
        frame_header_t h = {
            .msg_type = (uint8_t)(rand() & 0xFF),
            .flags    = (uint8_t)(rand() & 0xFF),
            .msg_id   = (uint16_t)rand(),
            .seq      = (uint16_t)rand(),
        };
        roundtrip(&h, p, len);
    }
}

void test_crc_corruption_detected(void) {
    frame_header_t h = {.msg_type = 0x01, .flags = 0, .msg_id = 9, .seq = 9};
    uint8_t p[16] = {1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16};
    uint8_t framed[FRAMING_MAX_FRAME];
    int n = framing_encode(&h, p, sizeof p, framed, sizeof framed);
    TEST_ASSERT_GREATER_THAN(0, n);

    /* Flip a bit in the middle of the frame body (keep it nonzero). */
    framed[n / 2] ^= 0x01;

    frame_header_t h2;
    uint8_t out_payload[FRAMING_MAX_PAYLOAD];
    int dec = framing_decode(framed, n, &h2, out_payload, sizeof out_payload);
    /* Either CRC fail (-1) or malformed after bit flip (-2) is acceptable; success is not. */
    TEST_ASSERT_LESS_THAN(0, dec);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_empty_payload);
    RUN_TEST(test_all_zero_payload);
    RUN_TEST(test_all_nonzero_payload);
    RUN_TEST(test_254_byte_boundary);
    RUN_TEST(test_random_fuzz);
    RUN_TEST(test_crc_corruption_detected);
    return UNITY_END();
}
```

- [ ] **Step 2: Append test_cobs target to host/CMakeLists.txt**

Add to the bottom of `host/CMakeLists.txt`:

```cmake
add_executable(test_cobs test_cobs.c unity.c)
target_link_libraries(test_cobs PRIVATE framing_lib)
add_test(NAME test_cobs COMMAND test_cobs)
```

- [ ] **Step 3: Run tests**

```bash
cmake --build host-build -j 8
ctest --test-dir host-build --output-on-failure
```

Expected: 2 tests pass (test_crc16, test_cobs). If COBS encode/decode has off-by-one issues, fix in `framing.c` (the trailing-zero handling is the most error-prone part) and re-run.

- [ ] **Step 4: Commit**

```bash
git add host/test_cobs.c host/CMakeLists.txt
git commit -m "test: add COBS round-trip tests including 254-byte boundary and fuzz"
```

### Task 3.8: Add framing to firmware build

**Files:**
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Add framing.c to BENCH_SOURCES**

In `CMakeLists.txt`, change `BENCH_SOURCES` to include `src/link/framing.c`:

```cmake
set(BENCH_SOURCES
    src/main.c
    src/port/hooks.c
    src/link/uart_link.c
    src/link/framing.c
)
```

- [ ] **Step 2: Build firmware**

```bash
cmake --build build --target pico_bench_1core pico_bench_2core -j 8
```

Expected: clean build.

- [ ] **Step 3: Commit**

```bash
git add CMakeLists.txt
git commit -m "build: add framing.c to firmware build"
```

---

## Milestone 4 — Custom-struct codecs (msg_custom) for all message types

Goal: packed-struct types and `encode`/`decode` functions for every `msg_type`. Same function-pointer signature as the (later) protobuf path. Host tests round-trip every message type.

### Task 4.1: Define msg_custom.h with packed structs

**Files:**
- Create: `src/msg/custom/msg_custom.h`

- [ ] **Step 1: Write the header**

```c
#ifndef MSG_CUSTOM_H
#define MSG_CUSTOM_H

#include <stdint.h>
#include <stddef.h>

#define MSG_TYPE_IMU_SAMPLE        0x01
#define MSG_TYPE_VARINT_PROBE      0x02
#define MSG_TYPE_CMD_PING          0x10
#define MSG_TYPE_CMD_SET_PARAM     0x11
#define MSG_TYPE_CMD_GET_TELEMETRY 0x12
#define MSG_TYPE_CMD_REBOOT        0x13
#define MSG_TYPE_BLOB_BEGIN        0x40
#define MSG_TYPE_BLOB_CHUNK        0x41
#define MSG_TYPE_BLOB_END          0x42
#define MSG_TYPE_RESP              0x80

#define MSG_CUSTOM_BLOB_CHUNK_MAX  1024
#define MSG_CUSTOM_RESP_VALUE_MAX  16

typedef struct __attribute__((packed)) {
    int16_t  ax, ay, az;
    int16_t  gx, gy, gz;
    int16_t  mx, my, mz;
    uint32_t timestamp_us;
} msg_imu_sample_t;

typedef struct __attribute__((packed)) {
    int32_t value;
} msg_varint_probe_t;

typedef struct __attribute__((packed)) {
    uint8_t  param_id;
    uint8_t  value_type; /* 0=u32, 1=i32, 2=f32 */
    uint32_t value;
} msg_cmd_set_param_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
} msg_cmd_reboot_t;

typedef struct __attribute__((packed)) {
    uint16_t stream_id;
    uint32_t total_len;
    uint16_t part_count;
} msg_blob_begin_t;

typedef struct __attribute__((packed)) {
    uint16_t stream_id;
    uint16_t idx;
    uint16_t bytes_len;            /* count of valid bytes in `bytes` */
    uint8_t  bytes[MSG_CUSTOM_BLOB_CHUNK_MAX];
} msg_blob_chunk_t;

typedef struct __attribute__((packed)) {
    uint16_t stream_id;
    uint32_t crc32;
} msg_blob_end_t;

typedef struct __attribute__((packed)) {
    uint16_t status;
    uint16_t value_len;
    uint8_t  value[MSG_CUSTOM_RESP_VALUE_MAX];
} msg_resp_t;

/* Encode/decode for a given msg_type. Return wire bytes written / consumed, or -1.
 * For empty messages (PING, GET_TELEMETRY) src/dst may be NULL and length is 0. */
int msg_custom_encode(uint8_t msg_type, const void *src, uint8_t *out, size_t out_cap);
int msg_custom_decode(uint8_t msg_type, const uint8_t *in, size_t in_len, void *dst, size_t dst_cap);

#endif
```

- [ ] **Step 2: Commit**

```bash
git add src/msg/custom/msg_custom.h
git commit -m "msg: declare custom packed-struct types for all message types"
```

### Task 4.2: Write failing custom-codec round-trip tests

**Files:**
- Create: `host/test_msg_custom.c`

- [ ] **Step 1: Write the tests**

```c
#include "unity.h"
#include "../src/msg/custom/msg_custom.h"
#include <string.h>

void setUp(void) {}
void tearDown(void) {}

void test_imu_roundtrip(void) {
    msg_imu_sample_t s = {.ax=100,.ay=-200,.az=300,.gx=-1,.gy=2,.gz=-3,
                          .mx=4,.my=-5,.mz=6,.timestamp_us=0xDEADBEEF};
    uint8_t buf[64];
    int n = msg_custom_encode(MSG_TYPE_IMU_SAMPLE, &s, buf, sizeof buf);
    TEST_ASSERT_EQUAL_INT(22, n);
    msg_imu_sample_t r = {0};
    int d = msg_custom_decode(MSG_TYPE_IMU_SAMPLE, buf, n, &r, sizeof r);
    TEST_ASSERT_EQUAL_INT(22, d);
    TEST_ASSERT_EQUAL_MEMORY(&s, &r, sizeof s);
}

void test_ping_empty_roundtrip(void) {
    uint8_t buf[8];
    int n = msg_custom_encode(MSG_TYPE_CMD_PING, NULL, buf, sizeof buf);
    TEST_ASSERT_EQUAL_INT(0, n);
    int d = msg_custom_decode(MSG_TYPE_CMD_PING, buf, 0, NULL, 0);
    TEST_ASSERT_EQUAL_INT(0, d);
}

void test_blob_chunk_variable_length(void) {
    msg_blob_chunk_t c = {.stream_id = 0x1234, .idx = 7, .bytes_len = 10};
    for (int i = 0; i < 10; i++) c.bytes[i] = (uint8_t)(i + 1);
    uint8_t buf[64];
    int n = msg_custom_encode(MSG_TYPE_BLOB_CHUNK, &c, buf, sizeof buf);
    /* stream_id(2)+idx(2)+bytes_len(2)+10 = 16 */
    TEST_ASSERT_EQUAL_INT(16, n);
    msg_blob_chunk_t r = {0};
    int d = msg_custom_decode(MSG_TYPE_BLOB_CHUNK, buf, n, &r, sizeof r);
    TEST_ASSERT_EQUAL_INT(16, d);
    TEST_ASSERT_EQUAL_UINT16(0x1234, r.stream_id);
    TEST_ASSERT_EQUAL_UINT16(7, r.idx);
    TEST_ASSERT_EQUAL_UINT16(10, r.bytes_len);
    TEST_ASSERT_EQUAL_MEMORY(c.bytes, r.bytes, 10);
}

void test_resp_roundtrip(void) {
    msg_resp_t s = {.status = 0xCAFE, .value_len = 4, .value = {1,2,3,4}};
    uint8_t buf[32];
    int n = msg_custom_encode(MSG_TYPE_RESP, &s, buf, sizeof buf);
    TEST_ASSERT_EQUAL_INT(2 + 2 + 4, n);
    msg_resp_t r = {0};
    int d = msg_custom_decode(MSG_TYPE_RESP, buf, n, &r, sizeof r);
    TEST_ASSERT_EQUAL_INT(8, d);
    TEST_ASSERT_EQUAL_UINT16(0xCAFE, r.status);
    TEST_ASSERT_EQUAL_UINT16(4, r.value_len);
    TEST_ASSERT_EQUAL_MEMORY(s.value, r.value, 4);
}

void test_unknown_type_returns_negative(void) {
    uint8_t buf[8] = {0};
    int n = msg_custom_encode(0xAA, buf, buf, sizeof buf);
    TEST_ASSERT_LESS_THAN(0, n);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_imu_roundtrip);
    RUN_TEST(test_ping_empty_roundtrip);
    RUN_TEST(test_blob_chunk_variable_length);
    RUN_TEST(test_resp_roundtrip);
    RUN_TEST(test_unknown_type_returns_negative);
    return UNITY_END();
}
```

- [ ] **Step 2: Append to host/CMakeLists.txt**

```cmake
add_library(msg_custom_lib STATIC ../src/msg/custom/msg_custom.c)
target_include_directories(msg_custom_lib PUBLIC ../src/msg/custom)

add_executable(test_msg_custom test_msg_custom.c unity.c)
target_link_libraries(test_msg_custom PRIVATE msg_custom_lib)
add_test(NAME test_msg_custom COMMAND test_msg_custom)
```

- [ ] **Step 3: Commit (test won't link yet — msg_custom.c missing)**

```bash
git add host/test_msg_custom.c host/CMakeLists.txt
git commit -m "test: add failing custom-codec round-trip tests"
```

### Task 4.3: Implement msg_custom.c

**Files:**
- Create: `src/msg/custom/msg_custom.c`

- [ ] **Step 1: Write the codec**

```c
#include "msg_custom.h"
#include <string.h>

/* All multi-byte fields are little-endian on the wire. The packed structs above
 * already match LE on Cortex-M33 and x86_64 (host), so memcpy works for fixed-
 * size messages. Variable-length messages need explicit length-aware copies.   */

static int encode_fixed(const void *src, size_t n, uint8_t *out, size_t out_cap) {
    if (n > out_cap) return -1;
    if (src && n) memcpy(out, src, n);
    return (int)n;
}

static int decode_fixed(const uint8_t *in, size_t in_len, void *dst, size_t dst_cap, size_t want) {
    if (in_len != want) return -1;
    if (want > dst_cap) return -1;
    if (dst && want) memcpy(dst, in, want);
    return (int)want;
}

int msg_custom_encode(uint8_t msg_type, const void *src, uint8_t *out, size_t out_cap) {
    switch (msg_type) {
        case MSG_TYPE_IMU_SAMPLE:    return encode_fixed(src, sizeof(msg_imu_sample_t), out, out_cap);
        case MSG_TYPE_VARINT_PROBE:  return encode_fixed(src, sizeof(msg_varint_probe_t), out, out_cap);
        case MSG_TYPE_CMD_PING:
        case MSG_TYPE_CMD_GET_TELEMETRY:
            return 0;
        case MSG_TYPE_CMD_SET_PARAM: return encode_fixed(src, sizeof(msg_cmd_set_param_t), out, out_cap);
        case MSG_TYPE_CMD_REBOOT:    return encode_fixed(src, sizeof(msg_cmd_reboot_t), out, out_cap);
        case MSG_TYPE_BLOB_BEGIN:    return encode_fixed(src, sizeof(msg_blob_begin_t), out, out_cap);
        case MSG_TYPE_BLOB_END:      return encode_fixed(src, sizeof(msg_blob_end_t), out, out_cap);
        case MSG_TYPE_BLOB_CHUNK: {
            const msg_blob_chunk_t *c = src;
            if (c->bytes_len > MSG_CUSTOM_BLOB_CHUNK_MAX) return -1;
            size_t n = 6u + c->bytes_len;
            if (n > out_cap) return -1;
            memcpy(out + 0, &c->stream_id, 2);
            memcpy(out + 2, &c->idx, 2);
            memcpy(out + 4, &c->bytes_len, 2);
            memcpy(out + 6, c->bytes, c->bytes_len);
            return (int)n;
        }
        case MSG_TYPE_RESP: {
            const msg_resp_t *r = src;
            if (r->value_len > MSG_CUSTOM_RESP_VALUE_MAX) return -1;
            size_t n = 4u + r->value_len;
            if (n > out_cap) return -1;
            memcpy(out + 0, &r->status, 2);
            memcpy(out + 2, &r->value_len, 2);
            memcpy(out + 4, r->value, r->value_len);
            return (int)n;
        }
        default: return -1;
    }
}

int msg_custom_decode(uint8_t msg_type, const uint8_t *in, size_t in_len, void *dst, size_t dst_cap) {
    switch (msg_type) {
        case MSG_TYPE_IMU_SAMPLE:    return decode_fixed(in, in_len, dst, dst_cap, sizeof(msg_imu_sample_t));
        case MSG_TYPE_VARINT_PROBE:  return decode_fixed(in, in_len, dst, dst_cap, sizeof(msg_varint_probe_t));
        case MSG_TYPE_CMD_PING:
        case MSG_TYPE_CMD_GET_TELEMETRY:
            return (in_len == 0) ? 0 : -1;
        case MSG_TYPE_CMD_SET_PARAM: return decode_fixed(in, in_len, dst, dst_cap, sizeof(msg_cmd_set_param_t));
        case MSG_TYPE_CMD_REBOOT:    return decode_fixed(in, in_len, dst, dst_cap, sizeof(msg_cmd_reboot_t));
        case MSG_TYPE_BLOB_BEGIN:    return decode_fixed(in, in_len, dst, dst_cap, sizeof(msg_blob_begin_t));
        case MSG_TYPE_BLOB_END:      return decode_fixed(in, in_len, dst, dst_cap, sizeof(msg_blob_end_t));
        case MSG_TYPE_BLOB_CHUNK: {
            if (in_len < 6 || dst_cap < sizeof(msg_blob_chunk_t)) return -1;
            msg_blob_chunk_t *c = dst;
            memcpy(&c->stream_id, in + 0, 2);
            memcpy(&c->idx,       in + 2, 2);
            memcpy(&c->bytes_len, in + 4, 2);
            if ((size_t)c->bytes_len + 6u != in_len) return -1;
            if (c->bytes_len > MSG_CUSTOM_BLOB_CHUNK_MAX) return -1;
            memcpy(c->bytes, in + 6, c->bytes_len);
            return (int)in_len;
        }
        case MSG_TYPE_RESP: {
            if (in_len < 4 || dst_cap < sizeof(msg_resp_t)) return -1;
            msg_resp_t *r = dst;
            memcpy(&r->status,    in + 0, 2);
            memcpy(&r->value_len, in + 2, 2);
            if ((size_t)r->value_len + 4u != in_len) return -1;
            if (r->value_len > MSG_CUSTOM_RESP_VALUE_MAX) return -1;
            memcpy(r->value, in + 4, r->value_len);
            return (int)in_len;
        }
        default: return -1;
    }
}
```

- [ ] **Step 2: Run host tests**

```bash
cmake --build host-build -j 8
ctest --test-dir host-build --output-on-failure
```

Expected: 3 tests pass (test_crc16, test_cobs, test_msg_custom).

- [ ] **Step 3: Add msg_custom.c to firmware build**

In `CMakeLists.txt` `BENCH_SOURCES`, append `src/msg/custom/msg_custom.c`. Also add `src` to `BENCH_INCLUDE_DIRS` if not already covered.

```bash
cmake --build build --target pico_bench_2core -j 8
```

- [ ] **Step 4: Commit**

```bash
git add src/msg/custom/msg_custom.c CMakeLists.txt
git commit -m "msg: implement custom packed-struct codecs for all message types"
```

---

## Milestone 5 — Protobuf path: nanopb integration and codec parity

Goal: identical message catalog implemented in nanopb. Same encode/decode signature as the custom path. Host round-trip tests pass.

### Task 5.1: Write messages.proto with nanopb static-sizing options

**Files:**
- Create: `src/msg/proto/messages.proto`
- Create: `src/msg/proto/messages.options`

- [ ] **Step 1: Write messages.proto**

```protobuf
syntax = "proto3";

package pb;

message ImuSample {
    sint32 ax = 1;
    sint32 ay = 2;
    sint32 az = 3;
    sint32 gx = 4;
    sint32 gy = 5;
    sint32 gz = 6;
    sint32 mx = 7;
    sint32 my = 8;
    sint32 mz = 9;
    fixed32 timestamp_us = 10;
}

message VarintProbe {
    sint32 value = 1;
}

message CmdSetParam {
    uint32 param_id = 1;
    oneof value {
        uint32 u32_value = 2;
        sint32 i32_value = 3;
        float  f32_value = 4;
    }
}

message CmdReboot {
    fixed32 magic = 1;
}

message BlobBegin {
    uint32 stream_id = 1;
    uint32 total_len = 2;
    uint32 part_count = 3;
}

message BlobChunk {
    uint32 stream_id = 1;
    uint32 idx = 2;
    bytes  data = 3;
}

message BlobEnd {
    uint32 stream_id = 1;
    fixed32 crc32 = 2;
}

message Resp {
    uint32 status = 1;
    bytes  value = 2;
}
```

- [ ] **Step 2: Write messages.options (nanopb static sizing)**

```
pb.BlobChunk.data    max_size:1024
pb.Resp.value        max_size:16
```

- [ ] **Step 3: Commit**

```bash
git add src/msg/proto/messages.proto src/msg/proto/messages.options
git commit -m "msg: add nanopb proto definitions and static-sizing options"
```

### Task 5.2: Wire nanopb into firmware CMake

**Files:**
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Add nanopb integration block**

Add to `CMakeLists.txt` after `pico_sdk_init()`:

```cmake
list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_LIST_DIR}/third_party/nanopb/extra)
find_package(Nanopb REQUIRED)

set(NANOPB_OPTIONS_DIR ${CMAKE_CURRENT_LIST_DIR}/src/msg/proto)
nanopb_generate_cpp(
    PROTO_SRCS PROTO_HDRS
    RELPATH ${CMAKE_CURRENT_LIST_DIR}/src/msg/proto
    ${CMAKE_CURRENT_LIST_DIR}/src/msg/proto/messages.proto
)

add_library(nanopb_runtime STATIC
    ${CMAKE_CURRENT_LIST_DIR}/third_party/nanopb/pb_common.c
    ${CMAKE_CURRENT_LIST_DIR}/third_party/nanopb/pb_encode.c
    ${CMAKE_CURRENT_LIST_DIR}/third_party/nanopb/pb_decode.c
)
target_include_directories(nanopb_runtime PUBLIC
    ${CMAKE_CURRENT_LIST_DIR}/third_party/nanopb
)
```

Append `${PROTO_SRCS}` to `BENCH_SOURCES` and add `${CMAKE_CURRENT_BINARY_DIR}` to `BENCH_INCLUDE_DIRS`. Link `nanopb_runtime` to both targets:

```cmake
target_link_libraries(pico_bench_1core PRIVATE
    pico_stdlib hardware_uart hardware_dma hardware_irq
    FreeRTOS-Kernel-Static
    nanopb_runtime
)
# (same for pico_bench_2core)
```

- [ ] **Step 2: Build firmware**

```bash
cmake -S . -B build -DPICO_SDK_PATH=$HOME/.pico-sdk/sdk/2.2.0
cmake --build build --target pico_bench_2core -j 8
```

Expected: nanopb generates `messages.pb.c` / `messages.pb.h` under `build/` and the firmware links cleanly.

- [ ] **Step 3: Commit**

```bash
git add CMakeLists.txt
git commit -m "build: integrate nanopb (generates messages.pb.c at build time)"
```

### Task 5.3: Write msg_proto wrapper (uniform encode/decode signature)

**Files:**
- Create: `src/msg/proto/msg_proto.h`
- Create: `src/msg/proto/msg_proto.c`

- [ ] **Step 1: Write msg_proto.h**

```c
#ifndef MSG_PROTO_H
#define MSG_PROTO_H

#include <stdint.h>
#include <stddef.h>

/* Returns wire bytes written / consumed, or -1.
 * `src` and `dst` are pointers to the corresponding nanopb-generated struct
 * (e.g. pb_ImuSample). Empty messages (PING, GET_TELEMETRY) take src=NULL,
 * out_cap=0, and return 0; decode similarly. */
int msg_proto_encode(uint8_t msg_type, const void *src, uint8_t *out, size_t out_cap);
int msg_proto_decode(uint8_t msg_type, const uint8_t *in, size_t in_len, void *dst);

#endif
```

- [ ] **Step 2: Write msg_proto.c**

```c
#include "msg_proto.h"
#include "messages.pb.h"
#include "pb_encode.h"
#include "pb_decode.h"
#include "msg/custom/msg_custom.h"  /* for MSG_TYPE_* constants */

static int encode_one(const pb_msgdesc_t *fields, const void *src, uint8_t *out, size_t out_cap) {
    pb_ostream_t s = pb_ostream_from_buffer(out, out_cap);
    if (!pb_encode(&s, fields, src)) return -1;
    return (int)s.bytes_written;
}

static int decode_one(const pb_msgdesc_t *fields, const uint8_t *in, size_t in_len, void *dst) {
    pb_istream_t s = pb_istream_from_buffer(in, in_len);
    if (!pb_decode(&s, fields, dst)) return -1;
    return (int)in_len;
}

int msg_proto_encode(uint8_t msg_type, const void *src, uint8_t *out, size_t out_cap) {
    switch (msg_type) {
        case MSG_TYPE_IMU_SAMPLE:        return encode_one(&pb_ImuSample_msg, src, out, out_cap);
        case MSG_TYPE_VARINT_PROBE:      return encode_one(&pb_VarintProbe_msg, src, out, out_cap);
        case MSG_TYPE_CMD_PING:
        case MSG_TYPE_CMD_GET_TELEMETRY: return 0;
        case MSG_TYPE_CMD_SET_PARAM:     return encode_one(&pb_CmdSetParam_msg, src, out, out_cap);
        case MSG_TYPE_CMD_REBOOT:        return encode_one(&pb_CmdReboot_msg, src, out, out_cap);
        case MSG_TYPE_BLOB_BEGIN:        return encode_one(&pb_BlobBegin_msg, src, out, out_cap);
        case MSG_TYPE_BLOB_CHUNK:        return encode_one(&pb_BlobChunk_msg, src, out, out_cap);
        case MSG_TYPE_BLOB_END:          return encode_one(&pb_BlobEnd_msg, src, out, out_cap);
        case MSG_TYPE_RESP:              return encode_one(&pb_Resp_msg, src, out, out_cap);
        default: return -1;
    }
}

int msg_proto_decode(uint8_t msg_type, const uint8_t *in, size_t in_len, void *dst) {
    switch (msg_type) {
        case MSG_TYPE_IMU_SAMPLE:        return decode_one(&pb_ImuSample_msg, in, in_len, dst);
        case MSG_TYPE_VARINT_PROBE:      return decode_one(&pb_VarintProbe_msg, in, in_len, dst);
        case MSG_TYPE_CMD_PING:
        case MSG_TYPE_CMD_GET_TELEMETRY: return (in_len == 0) ? 0 : -1;
        case MSG_TYPE_CMD_SET_PARAM:     return decode_one(&pb_CmdSetParam_msg, in, in_len, dst);
        case MSG_TYPE_CMD_REBOOT:        return decode_one(&pb_CmdReboot_msg, in, in_len, dst);
        case MSG_TYPE_BLOB_BEGIN:        return decode_one(&pb_BlobBegin_msg, in, in_len, dst);
        case MSG_TYPE_BLOB_CHUNK:        return decode_one(&pb_BlobChunk_msg, in, in_len, dst);
        case MSG_TYPE_BLOB_END:          return decode_one(&pb_BlobEnd_msg, in, in_len, dst);
        case MSG_TYPE_RESP:              return decode_one(&pb_Resp_msg, in, in_len, dst);
        default: return -1;
    }
}
```

- [ ] **Step 3: Add to firmware build**

Append `src/msg/proto/msg_proto.c` to `BENCH_SOURCES` in `CMakeLists.txt`.

```bash
cmake --build build --target pico_bench_2core -j 8
```

Expected: clean build.

- [ ] **Step 4: Commit**

```bash
git add src/msg/proto/msg_proto.h src/msg/proto/msg_proto.c CMakeLists.txt
git commit -m "msg: add msg_proto wrapper exposing uniform encode/decode signature"
```

### Task 5.4: Add proto round-trip test on host

**Files:**
- Create: `host/test_msg_proto.c`
- Modify: `host/CMakeLists.txt`

- [ ] **Step 1: Write the host CMake hooks for nanopb**

Append to `host/CMakeLists.txt`:

```cmake
list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_LIST_DIR}/../third_party/nanopb/extra)
find_package(Nanopb REQUIRED)

set(NANOPB_OPTIONS_DIR ${CMAKE_CURRENT_LIST_DIR}/../src/msg/proto)
nanopb_generate_cpp(
    HOST_PROTO_SRCS HOST_PROTO_HDRS
    RELPATH ${CMAKE_CURRENT_LIST_DIR}/../src/msg/proto
    ${CMAKE_CURRENT_LIST_DIR}/../src/msg/proto/messages.proto
)

add_library(nanopb_host STATIC
    ../third_party/nanopb/pb_common.c
    ../third_party/nanopb/pb_encode.c
    ../third_party/nanopb/pb_decode.c
    ${HOST_PROTO_SRCS}
)
target_include_directories(nanopb_host PUBLIC
    ../third_party/nanopb
    ${CMAKE_CURRENT_BINARY_DIR}
)

add_library(msg_proto_lib STATIC
    ../src/msg/proto/msg_proto.c
)
target_include_directories(msg_proto_lib PUBLIC
    ../src
    ${CMAKE_CURRENT_BINARY_DIR}
)
target_link_libraries(msg_proto_lib PUBLIC nanopb_host)

add_executable(test_msg_proto test_msg_proto.c unity.c)
target_link_libraries(test_msg_proto PRIVATE msg_proto_lib msg_custom_lib)
add_test(NAME test_msg_proto COMMAND test_msg_proto)
```

- [ ] **Step 2: Write test_msg_proto.c**

```c
#include "unity.h"
#include "../src/msg/proto/msg_proto.h"
#include "../src/msg/custom/msg_custom.h"
#include "messages.pb.h"
#include <string.h>

void setUp(void) {}
void tearDown(void) {}

void test_imu_proto_roundtrip(void) {
    pb_ImuSample s = pb_ImuSample_init_zero;
    s.ax = 100; s.ay = -200; s.az = 300;
    s.gx = -1;  s.gy = 2;    s.gz = -3;
    s.mx = 4;   s.my = -5;   s.mz = 6;
    s.timestamp_us = 0xDEADBEEF;

    uint8_t buf[64];
    int n = msg_proto_encode(MSG_TYPE_IMU_SAMPLE, &s, buf, sizeof buf);
    TEST_ASSERT_GREATER_THAN(0, n);

    pb_ImuSample r = pb_ImuSample_init_zero;
    int d = msg_proto_decode(MSG_TYPE_IMU_SAMPLE, buf, n, &r);
    TEST_ASSERT_EQUAL_INT(n, d);
    TEST_ASSERT_EQUAL_INT32(100, r.ax);
    TEST_ASSERT_EQUAL_INT32(-200, r.ay);
    TEST_ASSERT_EQUAL_INT32(300, r.az);
    TEST_ASSERT_EQUAL_UINT32(0xDEADBEEF, r.timestamp_us);
}

void test_blob_chunk_proto_roundtrip(void) {
    pb_BlobChunk c = pb_BlobChunk_init_zero;
    c.stream_id = 0x1234;
    c.idx = 7;
    c.data.size = 10;
    for (int i = 0; i < 10; i++) c.data.bytes[i] = (uint8_t)(i + 1);

    uint8_t buf[64];
    int n = msg_proto_encode(MSG_TYPE_BLOB_CHUNK, &c, buf, sizeof buf);
    TEST_ASSERT_GREATER_THAN(0, n);

    pb_BlobChunk r = pb_BlobChunk_init_zero;
    int d = msg_proto_decode(MSG_TYPE_BLOB_CHUNK, buf, n, &r);
    TEST_ASSERT_EQUAL_INT(n, d);
    TEST_ASSERT_EQUAL_UINT32(0x1234, r.stream_id);
    TEST_ASSERT_EQUAL_UINT32(7, r.idx);
    TEST_ASSERT_EQUAL_size_t(10, r.data.size);
    TEST_ASSERT_EQUAL_MEMORY(c.data.bytes, r.data.bytes, 10);
}

void test_varint_size_grows_with_value(void) {
    pb_VarintProbe small = {.value = 1};
    pb_VarintProbe large = {.value = 0x7FFFFFFF};
    uint8_t buf[16];
    int n_small = msg_proto_encode(MSG_TYPE_VARINT_PROBE, &small, buf, sizeof buf);
    int n_large = msg_proto_encode(MSG_TYPE_VARINT_PROBE, &large, buf, sizeof buf);
    TEST_ASSERT_GREATER_THAN(0, n_small);
    TEST_ASSERT_GREATER_THAN(n_small, n_large);
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_imu_proto_roundtrip);
    RUN_TEST(test_blob_chunk_proto_roundtrip);
    RUN_TEST(test_varint_size_grows_with_value);
    return UNITY_END();
}
```

- [ ] **Step 3: Run all host tests**

```bash
cmake -S host -B host-build
cmake --build host-build -j 8
ctest --test-dir host-build --output-on-failure
```

Expected: 4 tests pass. Note: `protoc` must be on PATH (install with `brew install protobuf` if missing).

- [ ] **Step 4: Commit**

```bash
git add host/test_msg_proto.c host/CMakeLists.txt
git commit -m "test: add nanopb codec round-trip tests including varint-size proof"
```

### Task 5.5: Wire framing + dispatch into firmware (full round-trip on hardware)

**Files:**
- Create: `src/msg/msg_dispatch.h`
- Create: `src/msg/msg_dispatch.c`

- [ ] **Step 1: Write msg_dispatch.h**

```c
#ifndef MSG_DISPATCH_H
#define MSG_DISPATCH_H

#include <stdint.h>
#include <stddef.h>

typedef enum {
    MSG_FORMAT_CUSTOM = 0,
    MSG_FORMAT_PROTO  = 1,
} msg_format_t;

int msg_dispatch_encode(msg_format_t fmt, uint8_t msg_type, const void *src,
                        uint8_t *out, size_t out_cap);
int msg_dispatch_decode(msg_format_t fmt, uint8_t msg_type,
                        const uint8_t *in, size_t in_len, void *dst, size_t dst_cap);

#endif
```

- [ ] **Step 2: Write msg_dispatch.c**

```c
#include "msg_dispatch.h"
#include "msg/custom/msg_custom.h"
#include "msg/proto/msg_proto.h"

int msg_dispatch_encode(msg_format_t fmt, uint8_t msg_type, const void *src,
                        uint8_t *out, size_t out_cap) {
    return (fmt == MSG_FORMAT_CUSTOM)
        ? msg_custom_encode(msg_type, src, out, out_cap)
        : msg_proto_encode(msg_type, src, out, out_cap);
}

int msg_dispatch_decode(msg_format_t fmt, uint8_t msg_type,
                        const uint8_t *in, size_t in_len, void *dst, size_t dst_cap) {
    if (fmt == MSG_FORMAT_CUSTOM) return msg_custom_decode(msg_type, in, in_len, dst, dst_cap);
    (void)dst_cap; /* proto decode validates internally */
    return msg_proto_decode(msg_type, in, in_len, dst);
}
```

- [ ] **Step 3: Add to firmware build and verify it compiles**

Append `src/msg/msg_dispatch.c` to `BENCH_SOURCES`. Build:

```bash
cmake --build build --target pico_bench_2core -j 8
```

- [ ] **Step 4: Commit**

```bash
git add src/msg/msg_dispatch.h src/msg/msg_dispatch.c CMakeLists.txt
git commit -m "msg: add msg_dispatch fan-out (custom vs protobuf format selection)"
```

---

## Milestone 6 — Microbench harness (critical-section, DWT cycle counter)

Goal: a function that, for `(format, msg_type, value, N)`, runs encode in a critical section, captures CPU cycles via DWT, runs decode, and emits a CSV row over USB CDC. Independent of UART. Validates encoder correctness with a `memcmp` self-check.

### Task 6.1: Add bench_timing utilities (DWT enable, time helpers)

**Files:**
- Create: `src/bench/bench_timing.h`
- Create: `src/bench/bench_timing.c`

- [ ] **Step 1: Write bench_timing.h**

```c
#ifndef BENCH_TIMING_H
#define BENCH_TIMING_H

#include <stdint.h>

void bench_timing_init(void);

static inline uint32_t bench_cycle_now(void) {
    extern volatile uint32_t * const bench_dwt_cyccnt;
    return *bench_dwt_cyccnt;
}

static inline void bench_cycle_reset(void) {
    extern volatile uint32_t * const bench_dwt_cyccnt;
    *bench_dwt_cyccnt = 0;
}

uint64_t bench_us_now(void);

typedef struct {
    uint32_t n;
    uint64_t sum;
    uint32_t min;
    uint32_t max;
    uint32_t samples[1024];
} bench_stats_t;

void bench_stats_reset(bench_stats_t *s);
void bench_stats_add(bench_stats_t *s, uint32_t v);
uint32_t bench_stats_p50(const bench_stats_t *s);
uint32_t bench_stats_p99(const bench_stats_t *s);

#endif
```

- [ ] **Step 2: Write bench_timing.c**

```c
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
```

- [ ] **Step 3: Add to firmware build and verify**

Append `src/bench/bench_timing.c` to `BENCH_SOURCES`. Build.

- [ ] **Step 4: Commit**

```bash
git add src/bench/bench_timing.h src/bench/bench_timing.c CMakeLists.txt
git commit -m "bench: add DWT cycle counter and percentile statistics helpers"
```

### Task 6.2: Implement bench_micro (critical-section microbench)

**Files:**
- Create: `src/bench/bench_micro.h`
- Create: `src/bench/bench_micro.c`

- [ ] **Step 1: Write bench_micro.h**

```c
#ifndef BENCH_MICRO_H
#define BENCH_MICRO_H

#include <stdint.h>
#include "msg/msg_dispatch.h"

/* Run N encode+decode iterations in a critical section. Print one CSV row per iter.
 * Returns 0 on success, -1 if any iteration self-check fails. */
int bench_micro_run_one(msg_format_t fmt, uint8_t msg_type,
                        const void *src_msg, void *scratch_msg,
                        const char *value_label, uint32_t iterations);

void bench_micro_print_header(void);

#endif
```

- [ ] **Step 2: Write bench_micro.c**

```c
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
```

- [ ] **Step 3: Add to firmware build**

Append `src/bench/bench_micro.c` to `BENCH_SOURCES`. Build.

- [ ] **Step 4: Commit**

```bash
git add src/bench/bench_micro.h src/bench/bench_micro.c CMakeLists.txt
git commit -m "bench: implement microbench harness with critical-section DWT timing"
```

### Task 6.3: Drive bench_micro from main.c and observe output

**Files:**
- Modify: `src/main.c`

- [ ] **Step 1: Replace smoke_task with a microbench task**

Replace `src/main.c` with:

```c
#include "FreeRTOS.h"
#include "task.h"
#include "pico/stdlib.h"
#include "bench/bench_timing.h"
#include "bench/bench_micro.h"
#include "msg/custom/msg_custom.h"
#include "msg/proto/msg_proto.h"
#include "messages.pb.h"
#include <stdio.h>
#include <string.h>

static StaticTask_t bench_tcb;
static StackType_t  bench_stack[2048];

#ifdef PICO_CONFIG_BUILD_NAME
#define BUILD_TAG PICO_CONFIG_BUILD_NAME
#else
#define BUILD_TAG (configNUMBER_OF_CORES == 1 ? "pico_bench_1core" : "pico_bench_2core")
#endif

static void bench_task(void *arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(2000)); /* USB CDC enumeration */
    bench_timing_init();
    printf("# build=%s cores=%u\n", BUILD_TAG, (unsigned)configNUMBER_OF_CORES);
    bench_micro_print_header();

    /* IMU_SAMPLE — both formats */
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

    /* VARINT_PROBE — sweep four values for both formats */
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
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
}

int main(void) {
    stdio_init_all();
    xTaskCreateStatic(bench_task, "bench", 2048, NULL, 4, bench_stack, &bench_tcb);
    vTaskStartScheduler();
    for (;;) { }
}
```

- [ ] **Step 2: Build, flash, capture CSV**

```bash
cmake --build build --target pico_bench_1core pico_bench_2core -j 8
```

Flash `pico_bench_2core.uf2`. Capture CSV:

```bash
screen /dev/tty.usbmodem* 115200 | tee /tmp/micro_2core.csv
```

(Press Ctrl-A then K to exit screen after `MICRO DONE`.)

Expected: 1000 rows for IMU custom, 1000 rows for IMU proto, then 1000 × 2 × 4 for varint sweep. Sample row:
```
BUILD,micro,proto,0x01,-,17,1842,2103,21
```

Replace `BUILD` with the build tag if you wire `PICO_CONFIG_BUILD_NAME` properly; otherwise the literal `BUILD` is fine for now (we'll fix in Milestone 12).

- [ ] **Step 3: Sanity-check the numbers**

Quick offline check — proto IMU encode should be ~1500–2500 cycles, custom ~50–150 cycles. Wire bytes: custom IMU = 22, proto IMU varies (sint32 zigzag of small values = 1–2 bytes each + 1-byte tag, plus fixed32 timestamp = 4+1, so ~20–25 bytes typical).

```bash
awk -F, '$3=="proto" && $4=="0x01" {print $7}' /tmp/micro_2core.csv | sort -n | head -5
awk -F, '$3=="custom" && $4=="0x01" {print $7}' /tmp/micro_2core.csv | sort -n | head -5
```

If proto is faster than custom for the IMU case, something is wrong — investigate before continuing.

- [ ] **Step 4: Commit**

```bash
git add src/main.c
git commit -m "bench: drive microbench from main, sweep IMU and varint cases"
```

---

## Milestone 7 — System bench: IMU_STREAM (frame send/recv path, endpoints A & B)

Goal: end-to-end UART path. Endpoint A streams `IMU_SAMPLE` frames; endpoint B receives, decodes, and counts; A reports throughput and B's stats. This milestone introduces the shared `link_send_frame`, `link_recv_frame`, `endpoint_a`, and `endpoint_b` infrastructure that later milestones extend.

### Task 7.1: Add link-level frame helpers (encode + send + recv + decode)

**Files:**
- Modify: `src/link/uart_link.h` (add frame-level helpers)
- Modify: `src/link/uart_link.c`

- [ ] **Step 1: Append to uart_link.h**

```c
#include "frame_header.h"

/* Encode a frame and send it. Returns 0 on success, -1 on encode error or buffer cap. */
int uart_link_send_frame(uart_link_t *link, const frame_header_t *h,
                         const uint8_t *payload, size_t payload_len);

/* Receive one complete frame (delimiter-bounded), decode it, populate *h_out, write
 * payload to payload_out. Returns payload length (>=0), -1 CRC, -2 malformed,
 * -3 timeout. */
int uart_link_recv_frame(uart_link_t *link, frame_header_t *h_out,
                         uint8_t *payload_out, size_t payload_cap,
                         TickType_t timeout);
```

- [ ] **Step 2: Implement the helpers in uart_link.c**

Add to `uart_link.c`:

```c
#include "framing.h"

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
```

- [ ] **Step 3: Build firmware**

```bash
cmake --build build --target pico_bench_2core -j 8
```

- [ ] **Step 4: Commit**

```bash
git add src/link/uart_link.h src/link/uart_link.c
git commit -m "link: add frame-level send/recv (encode+send and recv+decode)"
```

### Task 7.2: Define endpoint_a and endpoint_b skeletons + queues for stats

**Files:**
- Create: `src/app/endpoint_a.h`, `src/app/endpoint_a.c`
- Create: `src/app/endpoint_b.h`, `src/app/endpoint_b.c`

- [ ] **Step 1: Write endpoint_b.h**

```c
#ifndef ENDPOINT_B_H
#define ENDPOINT_B_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "queue.h"
#include "msg/msg_dispatch.h"

typedef struct {
    uint32_t frames_ok;
    uint32_t crc_errors;
    uint32_t frame_errors;
    uint32_t dropped_frames;       /* sequence gaps */
    uint32_t decode_errors;
    uint32_t last_seq;
    uint64_t last_rx_us;
    uint64_t inter_arrival_us_sum;
    uint32_t inter_arrival_samples;
} endpoint_b_stats_t;

/* Reset stats and (re)configure the format the receiver should expect. */
void endpoint_b_begin_test(msg_format_t fmt);

/* Snapshot current stats. */
void endpoint_b_get_stats(endpoint_b_stats_t *out);

/* Start the endpoint_b RX task. Call once at startup. */
void endpoint_b_start(void);

#endif
```

- [ ] **Step 2: Write endpoint_b.c**

```c
#include "endpoint_b.h"
#include "FreeRTOS.h"
#include "task.h"
#include "link/uart_link.h"
#include "link/framing.h"
#include "msg/msg_dispatch.h"
#include "msg/custom/msg_custom.h"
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
```

- [ ] **Step 3: Write endpoint_a.h**

```c
#ifndef ENDPOINT_A_H
#define ENDPOINT_A_H

#include <stdint.h>
#include "msg/msg_dispatch.h"

/* Run an IMU stream test: send N frames at the requested period (microseconds),
 * then collect endpoint_b stats and emit a CSV summary row. */
void endpoint_a_run_imu_stream(msg_format_t fmt, uint32_t n_frames, uint32_t period_us);

/* Initial handshake: ping endpoint_b until it answers. Call once after init. */
int endpoint_a_handshake(uint32_t timeout_ms);

void endpoint_a_start(void);

#endif
```

- [ ] **Step 4: Write endpoint_a.c**

```c
#include "endpoint_a.h"
#include "FreeRTOS.h"
#include "task.h"
#include "link/uart_link.h"
#include "msg/msg_dispatch.h"
#include "msg/custom/msg_custom.h"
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
```

- [ ] **Step 5: Add endpoint files to firmware build**

In `CMakeLists.txt`, add to `BENCH_SOURCES`:
```
src/app/endpoint_a.c
src/app/endpoint_b.c
```

- [ ] **Step 6: Commit**

```bash
git add src/app/endpoint_a.h src/app/endpoint_a.c src/app/endpoint_b.h src/app/endpoint_b.c CMakeLists.txt
git commit -m "app: add endpoint_a/endpoint_b skeletons with IMU_STREAM driver"
```

### Task 7.3: Wire IMU_STREAM into main and observe end-to-end

**Files:**
- Modify: `src/main.c`

- [ ] **Step 1: Replace the bench_task body**

Replace `bench_task` in `src/main.c` with:

```c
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

    endpoint_a_run_imu_stream(MSG_FORMAT_CUSTOM, 1000, 1000); /* 1 kHz IMU, 1 s */
    endpoint_a_run_imu_stream(MSG_FORMAT_PROTO,  1000, 1000);
    endpoint_a_run_imu_stream(MSG_FORMAT_CUSTOM, 5000, 200);  /* 5 kHz */
    endpoint_a_run_imu_stream(MSG_FORMAT_PROTO,  5000, 200);

    printf("SYSTEM IMU_STREAM DONE\n");
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
}
```

Add `#include "app/endpoint_a.h"` and `#include "app/endpoint_b.h"` near the top.

- [ ] **Step 2: Build and flash**

```bash
cmake --build build --target pico_bench_2core -j 8
```

Flash and capture:
```bash
screen /dev/tty.usbmodem* 115200 | tee /tmp/imu_stream_2core.csv
```

Expected: `SELFCHECK OK`, then 4 summary rows. `frames_ok` should equal `n_frames` (or be very close), `crc=0`, `frame=0`, `drops=0`. If not, investigate (most likely cause: TX buffer too small for 5 kHz — increase `TX_BUF_SIZE` in `uart_link.c` or reduce stream rate).

- [ ] **Step 3: Commit**

```bash
git add src/main.c
git commit -m "bench: wire IMU_STREAM into main, run at 1 kHz and 5 kHz for both formats"
```

---

## Milestone 8 — System bench: BLOB_TRANSFER (multipart 64 KB)

Goal: send a 64 KB blob from A to B in 1 KB chunks framed as `BLOB_BEGIN` + N × `BLOB_CHUNK` + `BLOB_END`. Endpoint B reassembles, computes CRC32 of the received bytes, compares against `BLOB_END.crc32`. Throughput, completion time, and integrity reported.

### Task 8.1: Add CRC32 helper

**Files:**
- Modify: `src/link/framing.h`, `src/link/framing.c`

- [ ] **Step 1: Append to framing.h**

```c
uint32_t framing_crc32_iso_hdlc(const uint8_t *data, size_t len);
```

- [ ] **Step 2: Append to framing.c**

```c
uint32_t framing_crc32_iso_hdlc(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : (crc >> 1);
        }
    }
    return crc ^ 0xFFFFFFFFu;
}
```

- [ ] **Step 3: Add a known-vector test**

Append to `host/test_crc16.c`:
```c
void test_crc32_iso_hdlc_known_vector_123456789(void) {
    uint16_t crc16 = framing_crc16_ccitt((const uint8_t *)"123456789", 9);
    (void)crc16;
    uint32_t crc32 = framing_crc32_iso_hdlc((const uint8_t *)"123456789", 9);
    TEST_ASSERT_EQUAL_HEX32(0xCBF43926u, crc32);
}
```
And add `RUN_TEST(test_crc32_iso_hdlc_known_vector_123456789);` to its `main`.

- [ ] **Step 4: Run host tests, then build firmware**

```bash
cmake --build host-build -j 8 && ctest --test-dir host-build --output-on-failure
cmake --build build --target pico_bench_2core -j 8
```

- [ ] **Step 5: Commit**

```bash
git add src/link/framing.h src/link/framing.c host/test_crc16.c
git commit -m "link: add CRC32-ISO-HDLC and unit test"
```

### Task 8.2: Add deterministic xorshift PRNG payload generator

**Files:**
- Create: `src/app/blob_source.h`, `src/app/blob_source.c`

- [ ] **Step 1: Write blob_source.h**

```c
#ifndef BLOB_SOURCE_H
#define BLOB_SOURCE_H
#include <stdint.h>
#include <stddef.h>

void blob_source_seed(uint32_t seed);
void blob_source_fill(uint8_t *out, size_t n);

#endif
```

- [ ] **Step 2: Write blob_source.c**

```c
#include "blob_source.h"

static uint32_t s_state;

void blob_source_seed(uint32_t seed) { s_state = seed ? seed : 0xDEADBEEFu; }

void blob_source_fill(uint8_t *out, size_t n) {
    uint32_t x = s_state;
    for (size_t i = 0; i < n; i++) {
        x ^= x << 13; x ^= x >> 17; x ^= x << 5;
        out[i] = (uint8_t)x;
    }
    s_state = x;
}
```

- [ ] **Step 3: Add to build**

Append `src/app/blob_source.c` to `BENCH_SOURCES`. Build.

- [ ] **Step 4: Commit**

```bash
git add src/app/blob_source.h src/app/blob_source.c CMakeLists.txt
git commit -m "app: add deterministic xorshift blob source"
```

### Task 8.3: Extend endpoint_b to reassemble blobs and verify CRC32

**Files:**
- Modify: `src/app/endpoint_b.c`

- [ ] **Step 1: Add blob state + handlers**

Replace `endpoint_b.c` with the version below (only the `epb_task` body and helpers change; storage was already there). Add at file scope:

```c
static uint32_t blob_running_crc;
static uint32_t blob_bytes_received;
static uint16_t blob_stream_id_active;
static uint32_t blob_total_len;
static uint16_t blob_part_count;
static uint16_t blob_parts_seen;
static int      blob_failed;
static SemaphoreHandle_t blob_done_sem;
static StaticSemaphore_t blob_done_sem_storage;

static void handle_blob_begin(const uint8_t *payload, size_t n) {
    if (g_fmt == MSG_FORMAT_PROTO) {
        pb_BlobBegin b = pb_BlobBegin_init_zero;
        pb_istream_t s = pb_istream_from_buffer(payload, n);
        if (!pb_decode(&s, &pb_BlobBegin_msg, &b)) { blob_failed = 1; return; }
        blob_stream_id_active = (uint16_t)b.stream_id;
        blob_total_len = b.total_len;
        blob_part_count = (uint16_t)b.part_count;
    } else {
        msg_blob_begin_t b;
        if (n != sizeof b) { blob_failed = 1; return; }
        memcpy(&b, payload, n);
        blob_stream_id_active = b.stream_id;
        blob_total_len = b.total_len;
        blob_part_count = b.part_count;
    }
    blob_running_crc = 0xFFFFFFFFu;
    blob_bytes_received = 0;
    blob_parts_seen = 0;
    blob_failed = 0;
}

static void handle_blob_chunk(const uint8_t *payload, size_t n) {
    if (blob_failed) return;
    const uint8_t *bytes; size_t bytes_n;
    if (g_fmt == MSG_FORMAT_PROTO) {
        pb_BlobChunk c = pb_BlobChunk_init_zero;
        pb_istream_t s = pb_istream_from_buffer(payload, n);
        if (!pb_decode(&s, &pb_BlobChunk_msg, &c)) { blob_failed = 1; return; }
        bytes = c.data.bytes;
        bytes_n = c.data.size;
    } else {
        msg_blob_chunk_t c;
        if (n < 6 || n > sizeof c) { blob_failed = 1; return; }
        memcpy(&c.stream_id, payload + 0, 2);
        memcpy(&c.idx,       payload + 2, 2);
        memcpy(&c.bytes_len, payload + 4, 2);
        memcpy(c.bytes, payload + 6, n - 6);
        bytes = c.bytes;
        bytes_n = c.bytes_len;
    }
    /* Update running CRC32 incrementally. */
    uint32_t crc = blob_running_crc;
    for (size_t i = 0; i < bytes_n; i++) {
        crc ^= bytes[i];
        for (int b = 0; b < 8; b++) crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : (crc >> 1);
    }
    blob_running_crc = crc;
    blob_bytes_received += bytes_n;
    blob_parts_seen++;
}

static void handle_blob_end(const uint8_t *payload, size_t n) {
    uint32_t expected_crc;
    if (g_fmt == MSG_FORMAT_PROTO) {
        pb_BlobEnd e = pb_BlobEnd_init_zero;
        pb_istream_t s = pb_istream_from_buffer(payload, n);
        if (!pb_decode(&s, &pb_BlobEnd_msg, &e)) { blob_failed = 1; goto done; }
        expected_crc = e.crc32;
    } else {
        msg_blob_end_t e;
        if (n != sizeof e) { blob_failed = 1; goto done; }
        memcpy(&e, payload, n);
        expected_crc = e.crc32;
    }
    uint32_t got_crc = blob_running_crc ^ 0xFFFFFFFFu;
    if (got_crc != expected_crc || blob_bytes_received != blob_total_len)
        blob_failed = 1;
done:
    xSemaphoreGive(blob_done_sem);
}
```

In `epb_task` after the existing decode/respond logic, add (keeping the lock semantics intact):

```c
    if (h.msg_type == MSG_TYPE_BLOB_BEGIN) handle_blob_begin(payload, h.payload_len);
    else if (h.msg_type == MSG_TYPE_BLOB_CHUNK) handle_blob_chunk(payload, h.payload_len);
    else if (h.msg_type == MSG_TYPE_BLOB_END) handle_blob_end(payload, h.payload_len);
```

In `endpoint_b_start`, initialize `blob_done_sem`:

```c
    blob_done_sem = xSemaphoreCreateBinaryStatic(&blob_done_sem_storage);
```

Add a public accessor in `endpoint_b.h`:

```c
typedef struct {
    int     failed;
    uint32_t bytes_received;
    uint16_t parts_seen;
} endpoint_b_blob_result_t;

int  endpoint_b_wait_blob(endpoint_b_blob_result_t *out, uint32_t timeout_ms);
```

Implement in endpoint_b.c:

```c
int endpoint_b_wait_blob(endpoint_b_blob_result_t *out, uint32_t timeout_ms) {
    if (xSemaphoreTake(blob_done_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) return -1;
    out->failed = blob_failed;
    out->bytes_received = blob_bytes_received;
    out->parts_seen = blob_parts_seen;
    return 0;
}
```

- [ ] **Step 2: Build firmware**

```bash
cmake --build build --target pico_bench_2core -j 8
```

- [ ] **Step 3: Commit**

```bash
git add src/app/endpoint_b.h src/app/endpoint_b.c
git commit -m "app: endpoint_b reassembles BLOB_BEGIN/CHUNK/END and verifies CRC32"
```

### Task 8.4: Add endpoint_a BLOB_TRANSFER driver and run from main

**Files:**
- Modify: `src/app/endpoint_a.h`, `src/app/endpoint_a.c`, `src/main.c`

- [ ] **Step 1: Append to endpoint_a.h**

```c
void endpoint_a_run_blob_transfer(msg_format_t fmt, uint32_t total_bytes, uint16_t chunk_bytes);
```

- [ ] **Step 2: Append to endpoint_a.c**

```c
#include "app/blob_source.h"
#include "link/framing.h"
#include "app/endpoint_b.h"

void endpoint_a_run_blob_transfer(msg_format_t fmt, uint32_t total_bytes, uint16_t chunk_bytes) {
    uart_link_t *tx = uart_link_get(UART_LINK_0);
    endpoint_b_begin_test(fmt);

    /* Pre-generate the blob and compute expected CRC32. */
    static uint8_t blob[65536];
    if (total_bytes > sizeof blob) return;
    blob_source_seed(0xCAFEBABEu);
    blob_source_fill(blob, total_bytes);
    uint32_t expected_crc = framing_crc32_iso_hdlc(blob, total_bytes);

    uint16_t parts = (uint16_t)((total_bytes + chunk_bytes - 1) / chunk_bytes);
    uint16_t stream_id = 0x9001;
    uint8_t  payload[FRAMING_MAX_PAYLOAD];

    uint64_t t0 = bench_us_now();

    /* BEGIN */
    if (fmt == MSG_FORMAT_PROTO) {
        pb_BlobBegin b = {.stream_id = stream_id, .total_len = total_bytes, .part_count = parts};
        int n = msg_proto_encode(MSG_TYPE_BLOB_BEGIN, &b, payload, sizeof payload);
        frame_header_t h = {.msg_type=MSG_TYPE_BLOB_BEGIN, .flags=FRAME_FLAG_PROTOBUF, .msg_id=stream_id, .seq=0};
        uart_link_send_frame(tx, &h, payload, (size_t)n);
    } else {
        msg_blob_begin_t b = {.stream_id=stream_id, .total_len=total_bytes, .part_count=parts};
        int n = msg_custom_encode(MSG_TYPE_BLOB_BEGIN, &b, payload, sizeof payload);
        frame_header_t h = {.msg_type=MSG_TYPE_BLOB_BEGIN, .flags=0, .msg_id=stream_id, .seq=0};
        uart_link_send_frame(tx, &h, payload, (size_t)n);
    }

    /* CHUNKs */
    for (uint16_t i = 0; i < parts; i++) {
        uint32_t off = (uint32_t)i * chunk_bytes;
        uint16_t len = (uint16_t)((total_bytes - off > chunk_bytes) ? chunk_bytes : (total_bytes - off));
        int n;
        if (fmt == MSG_FORMAT_PROTO) {
            pb_BlobChunk c = pb_BlobChunk_init_zero;
            c.stream_id = stream_id; c.idx = i; c.data.size = len;
            memcpy(c.data.bytes, blob + off, len);
            n = msg_proto_encode(MSG_TYPE_BLOB_CHUNK, &c, payload, sizeof payload);
        } else {
            msg_blob_chunk_t c = {.stream_id=stream_id, .idx=i, .bytes_len=len};
            memcpy(c.bytes, blob + off, len);
            n = msg_custom_encode(MSG_TYPE_BLOB_CHUNK, &c, payload, sizeof payload);
        }
        frame_header_t h = {
            .msg_type=MSG_TYPE_BLOB_CHUNK,
            .flags=(fmt==MSG_FORMAT_PROTO)?FRAME_FLAG_PROTOBUF:0,
            .msg_id=stream_id,
            .seq=(uint16_t)(i + 1),
        };
        uart_link_send_frame(tx, &h, payload, (size_t)n);
    }

    /* END */
    if (fmt == MSG_FORMAT_PROTO) {
        pb_BlobEnd e = {.stream_id=stream_id, .crc32=expected_crc};
        int n = msg_proto_encode(MSG_TYPE_BLOB_END, &e, payload, sizeof payload);
        frame_header_t h = {.msg_type=MSG_TYPE_BLOB_END, .flags=FRAME_FLAG_PROTOBUF, .msg_id=stream_id, .seq=(uint16_t)(parts+1)};
        uart_link_send_frame(tx, &h, payload, (size_t)n);
    } else {
        msg_blob_end_t e = {.stream_id=stream_id, .crc32=expected_crc};
        int n = msg_custom_encode(MSG_TYPE_BLOB_END, &e, payload, sizeof payload);
        frame_header_t h = {.msg_type=MSG_TYPE_BLOB_END, .flags=0, .msg_id=stream_id, .seq=(uint16_t)(parts+1)};
        uart_link_send_frame(tx, &h, payload, (size_t)n);
    }

    endpoint_b_blob_result_t r;
    int rc = endpoint_b_wait_blob(&r, 5000);
    uint64_t t1 = bench_us_now();
    uint64_t dur = t1 - t0;
    uint32_t bps = (uint32_t)((uint64_t)total_bytes * 1000000ull / (dur ? dur : 1));
    printf("BUILD,system,%s,BLOB_TRANSFER,size=%u,chunk=%u,parts=%u,duration_us=%u,bytes_per_sec=%u,ok=%d,received=%u\n",
           (fmt==MSG_FORMAT_PROTO)?"proto":"custom",
           (unsigned)total_bytes, (unsigned)chunk_bytes, (unsigned)parts,
           (unsigned)dur, (unsigned)bps,
           (rc==0 && !r.failed) ? 1 : 0, (unsigned)r.bytes_received);
}
```

- [ ] **Step 3: Call from main bench_task (after IMU_STREAM)**

```c
endpoint_a_run_blob_transfer(MSG_FORMAT_CUSTOM, 65536, 1024);
endpoint_a_run_blob_transfer(MSG_FORMAT_PROTO,  65536, 1024);
printf("SYSTEM BLOB_TRANSFER DONE\n");
```

- [ ] **Step 4: Build, flash, observe**

Expected: two summary rows, both with `ok=1`. At 1 Mbaud (≈ 100 KB/s wire), 64 KB transfer takes ~700 ms; reported `bytes_per_sec` should be ~80 000–95 000 (overhead from framing + nanopb).

If `ok=0`: most likely the `BLOB_CHUNK` payload exceeds `FRAMING_MAX_PAYLOAD` (512). Either reduce `chunk_bytes` to 480 or increase `FRAMING_MAX_PAYLOAD` to 1280 in `framing.h` and rebuild host tests.

- [ ] **Step 5: Commit**

```bash
git add src/app/endpoint_a.h src/app/endpoint_a.c src/main.c
git commit -m "bench: add BLOB_TRANSFER 64 KB system regime for both formats"
```

---

## Milestone 9 — System bench: CMD_RTT (request/response latency)

Goal: A sends `CMD_PING`, B replies with `RESP` carrying matching `msg_id`. A measures RTT per request, reports p50 / p99.

### Task 9.1: Add endpoint_a CMD_RTT driver

**Files:**
- Modify: `src/app/endpoint_a.h`, `src/app/endpoint_a.c`

- [ ] **Step 1: Append to endpoint_a.h**

```c
void endpoint_a_run_cmd_rtt(msg_format_t fmt, uint32_t n);
```

- [ ] **Step 2: Append to endpoint_a.c**

```c
#include "bench/bench_timing.h"

void endpoint_a_run_cmd_rtt(msg_format_t fmt, uint32_t n) {
    uart_link_t *u = uart_link_get(UART_LINK_0);
    endpoint_b_begin_test(fmt);

    bench_stats_t st; bench_stats_reset(&st);
    uint8_t payload[64];
    uint32_t timeouts = 0, mismatches = 0;

    for (uint32_t i = 0; i < n; i++) {
        uint16_t id = (uint16_t)(0x4000u | (i & 0x3FFF));
        frame_header_t h = {
            .msg_type = MSG_TYPE_CMD_PING,
            .flags = (fmt == MSG_FORMAT_PROTO) ? FRAME_FLAG_PROTOBUF : 0,
            .msg_id = id,
            .seq = (uint16_t)i,
        };
        uint64_t t0 = bench_us_now();
        uart_link_send_frame(u, &h, NULL, 0);

        frame_header_t r;
        int dec = uart_link_recv_frame(u, &r, payload, sizeof payload, pdMS_TO_TICKS(50));
        uint64_t t1 = bench_us_now();
        if (dec < 0) { timeouts++; continue; }
        if (r.msg_type != MSG_TYPE_RESP || r.msg_id != id) { mismatches++; continue; }

        uint32_t rtt_us = (uint32_t)(t1 - t0);
        bench_stats_add(&st, rtt_us);
    }

    printf("BUILD,system,%s,CMD_RTT,n=%u,n_ok=%u,p50_us=%u,p99_us=%u,timeouts=%u,mismatches=%u\n",
           (fmt == MSG_FORMAT_PROTO) ? "proto" : "custom",
           (unsigned)n, (unsigned)st.n,
           (unsigned)bench_stats_p50(&st), (unsigned)bench_stats_p99(&st),
           (unsigned)timeouts, (unsigned)mismatches);
}
```

- [ ] **Step 3: Call from main bench_task**

```c
endpoint_a_run_cmd_rtt(MSG_FORMAT_CUSTOM, 500);
endpoint_a_run_cmd_rtt(MSG_FORMAT_PROTO,  500);
printf("SYSTEM CMD_RTT DONE\n");
```

- [ ] **Step 4: Build, flash, observe**

Expected: two summary rows, `timeouts=0`, `mismatches=0`. At 1 Mbaud RTT should be on the order of 200–600 µs.

- [ ] **Step 5: Commit**

```bash
git add src/app/endpoint_a.h src/app/endpoint_a.c src/main.c
git commit -m "bench: add CMD_RTT system regime measuring request/response latency"
```

---

## Milestone 10 — System bench: FULL_DUPLEX (concurrent uplink + downlink)

Goal: A streams `IMU_SAMPLE` uplink while B streams `IMU_SAMPLE` downlink, both for 5 seconds. Measures dropped frames, achieved rate per direction. The dual-core build can run uplink encode on core 0 and downlink decode on core 1 in parallel; the single-core build interleaves on one core.

### Task 10.1: Add endpoint_b downlink producer task

**Files:**
- Modify: `src/app/endpoint_b.h`, `src/app/endpoint_b.c`

- [ ] **Step 1: Append to endpoint_b.h**

```c
typedef struct {
    uint32_t frames_sent_b_to_a;
} endpoint_b_uplink_stats_t;

void endpoint_b_start_downlink(msg_format_t fmt, uint32_t period_us, uint32_t n_frames);
void endpoint_b_get_uplink_stats(endpoint_b_uplink_stats_t *out);
void endpoint_b_join_downlink(uint32_t timeout_ms);
```

- [ ] **Step 2: Append to endpoint_b.c**

```c
static StaticTask_t epb_dl_tcb;
static StackType_t  epb_dl_stack[2048];
static TaskHandle_t epb_dl_handle = NULL;
static SemaphoreHandle_t epb_dl_done_sem;
static StaticSemaphore_t epb_dl_done_sem_storage;
static msg_format_t      g_dl_fmt;
static uint32_t          g_dl_period_us;
static uint32_t          g_dl_n;
static endpoint_b_uplink_stats_t g_uplink_stats;

static void epb_downlink_task(void *arg) {
    (void)arg;
    uart_link_t *tx = uart_link_get(UART_LINK_1);
    uint8_t payload[64];
    g_uplink_stats.frames_sent_b_to_a = 0;
    uint64_t next = bench_us_now();
    for (uint32_t i = 0; i < g_dl_n; i++) {
        int n;
        if (g_dl_fmt == MSG_FORMAT_PROTO) {
            pb_ImuSample s = pb_ImuSample_init_zero;
            s.ax = 1; s.ay = 2; s.az = 3;
            s.timestamp_us = (uint32_t)bench_us_now();
            n = msg_proto_encode(MSG_TYPE_IMU_SAMPLE, &s, payload, sizeof payload);
        } else {
            msg_imu_sample_t s = {.ax=1,.ay=2,.az=3,.timestamp_us=(uint32_t)bench_us_now()};
            n = msg_custom_encode(MSG_TYPE_IMU_SAMPLE, &s, payload, sizeof payload);
        }
        frame_header_t h = {
            .msg_type = MSG_TYPE_IMU_SAMPLE,
            .flags = (g_dl_fmt == MSG_FORMAT_PROTO) ? FRAME_FLAG_PROTOBUF : 0,
            .msg_id = (uint16_t)i,
            .seq = (uint16_t)i,
        };
        uart_link_send_frame(tx, &h, payload, (size_t)n);
        g_uplink_stats.frames_sent_b_to_a++;

        next += g_dl_period_us;
        uint64_t now = bench_us_now();
        if (now < next) {
            uint32_t d = (uint32_t)(next - now);
            if (d >= 1000) vTaskDelay(pdMS_TO_TICKS(d / 1000));
        }
    }
    xSemaphoreGive(epb_dl_done_sem);
    vTaskDelete(NULL);
}

void endpoint_b_start_downlink(msg_format_t fmt, uint32_t period_us, uint32_t n_frames) {
    g_dl_fmt = fmt;
    g_dl_period_us = period_us;
    g_dl_n = n_frames;
    if (epb_dl_done_sem == NULL) {
        epb_dl_done_sem = xSemaphoreCreateBinaryStatic(&epb_dl_done_sem_storage);
    }
    epb_dl_handle = xTaskCreateStatic(epb_downlink_task, "epBdl", 2048, NULL, 4,
                                      epb_dl_stack, &epb_dl_tcb);
#if configNUMBER_OF_CORES > 1
    vTaskCoreAffinitySet(epb_dl_handle, (UBaseType_t)1 << 1);
#endif
}

void endpoint_b_get_uplink_stats(endpoint_b_uplink_stats_t *out) { *out = g_uplink_stats; }

void endpoint_b_join_downlink(uint32_t timeout_ms) {
    xSemaphoreTake(epb_dl_done_sem, pdMS_TO_TICKS(timeout_ms));
}
```

- [ ] **Step 3: Commit**

```bash
git add src/app/endpoint_b.h src/app/endpoint_b.c
git commit -m "app: endpoint_b can stream downlink IMU frames concurrently"
```

### Task 10.2: Add endpoint_a downlink-RX counter and FULL_DUPLEX driver

**Files:**
- Modify: `src/app/endpoint_a.h`, `src/app/endpoint_a.c`

- [ ] **Step 1: Append to endpoint_a.h**

```c
void endpoint_a_run_full_duplex(msg_format_t fmt, uint32_t duration_ms, uint32_t period_us);
```

- [ ] **Step 2: Append to endpoint_a.c**

```c
typedef struct {
    uint32_t frames_received_from_b;
    uint32_t crc_errors;
    uint32_t frame_errors;
} epa_downlink_stats_t;

static epa_downlink_stats_t g_epa_dl_stats;
static volatile int g_epa_dl_running;

static StaticTask_t epa_dl_rx_tcb;
static StackType_t  epa_dl_rx_stack[2048];

static void epa_dl_rx_task(void *arg) {
    (void)arg;
    uart_link_t *rx = uart_link_get(UART_LINK_0);
    uint8_t payload[FRAMING_MAX_PAYLOAD];
    while (g_epa_dl_running) {
        frame_header_t h;
        int dec = uart_link_recv_frame(rx, &h, payload, sizeof payload, pdMS_TO_TICKS(50));
        if (dec >= 0) g_epa_dl_stats.frames_received_from_b++;
        else if (dec == -1) g_epa_dl_stats.crc_errors++;
        else if (dec == -2) g_epa_dl_stats.frame_errors++;
    }
    vTaskDelete(NULL);
}

void endpoint_a_run_full_duplex(msg_format_t fmt, uint32_t duration_ms, uint32_t period_us) {
    uart_link_t *tx = uart_link_get(UART_LINK_0);
    endpoint_b_begin_test(fmt);
    memset(&g_epa_dl_stats, 0, sizeof g_epa_dl_stats);

    uint32_t total_frames = (duration_ms * 1000u) / period_us;
    /* Kick off B's downlink. */
    endpoint_b_start_downlink(fmt, period_us, total_frames);

    /* Start A's downlink-RX counter task. */
    g_epa_dl_running = 1;
    TaskHandle_t rxh = xTaskCreateStatic(epa_dl_rx_task, "epaDlRx", 2048, NULL, 4,
                                         epa_dl_rx_stack, &epa_dl_rx_tcb);
#if configNUMBER_OF_CORES > 1
    vTaskCoreAffinitySet(rxh, (UBaseType_t)1 << 0);
#else
    (void)rxh;
#endif

    /* A sends uplink for the same total_frames at the same rate. */
    uint64_t t0 = bench_us_now();
    uint64_t next = t0;
    for (uint32_t i = 0; i < total_frames; i++) {
        send_imu(tx, fmt, (uint16_t)i, (uint16_t)i);
        next += period_us;
        uint64_t now = bench_us_now();
        if (now < next) {
            uint32_t d = (uint32_t)(next - now);
            if (d >= 1000) vTaskDelay(pdMS_TO_TICKS(d / 1000));
        }
    }
    endpoint_b_join_downlink(2000);
    g_epa_dl_running = 0;
    vTaskDelay(pdMS_TO_TICKS(100));
    uint64_t t1 = bench_us_now();

    endpoint_b_stats_t bs; endpoint_b_get_stats(&bs);
    endpoint_b_uplink_stats_t bus; endpoint_b_get_uplink_stats(&bus);

    printf("BUILD,system,%s,FULL_DUPLEX,duration_us=%u,period_us=%u,uplink_sent=%u,uplink_recv=%u,downlink_sent=%u,downlink_recv=%u,crc=%u,frame=%u,drops=%u\n",
           (fmt==MSG_FORMAT_PROTO)?"proto":"custom",
           (unsigned)(t1 - t0), (unsigned)period_us,
           (unsigned)total_frames, (unsigned)bs.frames_ok,
           (unsigned)bus.frames_sent_b_to_a, (unsigned)g_epa_dl_stats.frames_received_from_b,
           (unsigned)(bs.crc_errors + g_epa_dl_stats.crc_errors),
           (unsigned)(bs.frame_errors + g_epa_dl_stats.frame_errors),
           (unsigned)bs.dropped_frames);
}
```

- [ ] **Step 3: Call from main bench_task**

```c
endpoint_a_run_full_duplex(MSG_FORMAT_CUSTOM, 2000, 500); /* 2 kHz each direction, 2 s */
endpoint_a_run_full_duplex(MSG_FORMAT_PROTO,  2000, 500);
printf("SYSTEM FULL_DUPLEX DONE\n");
```

- [ ] **Step 4: Build, flash both targets, observe**

Flash `pico_bench_2core.uf2` and capture. Repeat with `pico_bench_1core.uf2`. Compare:
- 2-core build should achieve `uplink_recv ≈ uplink_sent` and `downlink_recv ≈ downlink_sent` at 2 kHz with low drops.
- 1-core build will likely show degraded recv counts at high rates (the interesting result).

- [ ] **Step 5: Commit**

```bash
git add src/app/endpoint_a.h src/app/endpoint_a.c src/main.c
git commit -m "bench: add FULL_DUPLEX system regime (concurrent uplink + downlink)"
```

---

## Milestone 11 — Error counters and SELFCHECK gating

Goal: per-cell error counters appear in CSV, and a run with any nonzero counter prints an explicit `RUN INVALID` trailer. Also tighten the SELFCHECK before any bench cell runs.

### Task 11.1: Add a global error-summary trailer

**Files:**
- Modify: `src/app/endpoint_a.c`
- Modify: `src/main.c`

- [ ] **Step 1: Add a run-level error tally**

In `endpoint_a.c` add file-scope:

```c
static uint32_t g_total_errs;

static void tally(uint32_t crc, uint32_t frame, uint32_t drops, uint32_t dec) {
    g_total_errs += crc + frame + drops + dec;
}

uint32_t endpoint_a_total_errors(void) { return g_total_errs; }
```

After each `printf("BUILD,system,...")` row, call `tally(crc, frame, drops, dec)` (sum the relevant fields from that row).

Declare in `endpoint_a.h`: `uint32_t endpoint_a_total_errors(void);`

- [ ] **Step 2: Print final RUN status from main**

In `bench_task` after all sub-tests:

```c
uint32_t errs = endpoint_a_total_errors();
printf("RUN %s total_errors=%u\n", (errs == 0) ? "VALID" : "INVALID", (unsigned)errs);
```

- [ ] **Step 3: Build, flash, observe**

Expected: `RUN VALID total_errors=0` after all sub-tests on a properly wired board. Tampering with the jumpers should show `RUN INVALID`.

- [ ] **Step 4: Commit**

```bash
git add src/app/endpoint_a.h src/app/endpoint_a.c src/main.c
git commit -m "bench: tally per-cell errors and emit RUN VALID/INVALID trailer"
```

### Task 11.2: Tighten the SELFCHECK to also exercise frame round-trip

**Files:**
- Modify: `src/app/endpoint_a.c`

- [ ] **Step 1: Replace `endpoint_a_handshake` with a 5-PING burst**

```c
int endpoint_a_handshake(uint32_t timeout_ms) {
    uart_link_t *u = uart_link_get(UART_LINK_0);
    uint8_t payload[16];
    for (int i = 0; i < 5; i++) {
        frame_header_t h = {.msg_type=MSG_TYPE_CMD_PING, .flags=0, .msg_id=(uint16_t)(0xA000+i), .seq=(uint16_t)i};
        endpoint_b_begin_test(MSG_FORMAT_CUSTOM);
        uart_link_send_frame(u, &h, NULL, 0);
        frame_header_t r;
        int dec = uart_link_recv_frame(u, &r, payload, sizeof payload, pdMS_TO_TICKS(timeout_ms));
        if (dec < 0 || r.msg_type != MSG_TYPE_RESP || r.msg_id != h.msg_id) return -1;
    }
    return 0;
}
```

- [ ] **Step 2: Build, flash, verify SELFCHECK still prints OK**

- [ ] **Step 3: Commit**

```bash
git add src/app/endpoint_a.c
git commit -m "bench: tighten SELFCHECK to a 5-PING round-trip burst"
```

---

## Milestone 12 — CSV header polish; comparable output across both builds

Goal: the CSV emitted by `pico_bench_1core.uf2` and `pico_bench_2core.uf2` differ only in the `build` column (and the single-vs-multi-core deltas in numbers). Also expose the git SHA in the header line, and run system tests at the three baud points required by spec §6.3.

### Task 12.0: Run system tests at three baud points (115200 / 1M / 3M)

**Files:**
- Modify: `src/main.c`

- [ ] **Step 1: Wrap the system-test calls in a baud sweep**

In `bench_task`, refactor: run microbench once (it's baud-independent), then run system tests inside a loop. Replace the post-microbench block with:

```c
    /* System tests across three baud points. */
    const uint32_t bauds[] = { 115200u, 1000000u, 3000000u };
    for (size_t bi = 0; bi < sizeof bauds / sizeof bauds[0]; bi++) {
        uart_link_init_all(bauds[bi]);
        vTaskDelay(pdMS_TO_TICKS(100));
        if (endpoint_a_handshake(500) != 0) {
            printf("# baud=%u handshake FAIL — skipping\n", (unsigned)bauds[bi]);
            continue;
        }
        printf("# baud=%u\n", (unsigned)bauds[bi]);

        endpoint_a_run_imu_stream(MSG_FORMAT_CUSTOM, 1000, 1000);
        endpoint_a_run_imu_stream(MSG_FORMAT_PROTO,  1000, 1000);
        endpoint_a_run_imu_stream(MSG_FORMAT_CUSTOM, 5000, 200);
        endpoint_a_run_imu_stream(MSG_FORMAT_PROTO,  5000, 200);

        endpoint_a_run_blob_transfer(MSG_FORMAT_CUSTOM, 65536, 1024);
        endpoint_a_run_blob_transfer(MSG_FORMAT_PROTO,  65536, 1024);

        endpoint_a_run_cmd_rtt(MSG_FORMAT_CUSTOM, 500);
        endpoint_a_run_cmd_rtt(MSG_FORMAT_PROTO,  500);

        endpoint_a_run_full_duplex(MSG_FORMAT_CUSTOM, 2000, 500);
        endpoint_a_run_full_duplex(MSG_FORMAT_PROTO,  2000, 500);
    }
```

Make sure each CSV row also reports the active baud — extend the `printf("BUILD,system,...")` lines in `endpoint_a.c` to include a `baud=%u` column. Add a file-scope `static uint32_t g_baud;` in `endpoint_a.c`, set it from a new `endpoint_a_set_baud(uint32_t)` setter called from `bench_task` right after `uart_link_init_all(...)`, and include `g_baud` in every system-CSV row.

- [ ] **Step 2: Build, flash, observe**

```bash
cmake --build build --target pico_bench_2core -j 8
```

Flash and capture. Expected: the system test block repeats three times with `baud=115200`, `baud=1000000`, `baud=3000000` headers. Note: at 3 Mbaud the PL011 may need clock/divisor verification — if `RUN INVALID` appears only at 3 Mbaud, drop to `2000000` or `2500000`.

- [ ] **Step 3: Commit**

```bash
git add src/main.c src/app/endpoint_a.h src/app/endpoint_a.c
git commit -m "bench: run system tests across three baud points (115200/1M/3M)"
```

### Task 12.1: Inject build name and git SHA at compile time

**Files:**
- Modify: `CMakeLists.txt`

- [ ] **Step 1: Capture git SHA and pass build name**

Add to `CMakeLists.txt` before the targets:

```cmake
execute_process(
    COMMAND git rev-parse --short=12 HEAD
    WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
    OUTPUT_VARIABLE GIT_SHORT_SHA
    OUTPUT_STRIP_TRAILING_WHITESPACE
)
```

For each target, add:
```cmake
target_compile_definitions(pico_bench_1core PRIVATE
    configNUMBER_OF_CORES=1
    BUILD_NAME="pico_bench_1core"
    GIT_SHA="${GIT_SHORT_SHA}"
)
target_compile_definitions(pico_bench_2core PRIVATE
    configNUMBER_OF_CORES=2
    BUILD_NAME="pico_bench_2core"
    GIT_SHA="${GIT_SHORT_SHA}"
)
```

- [ ] **Step 2: Use them in main.c**

Replace the `BUILD_TAG` macro block with:
```c
#ifndef BUILD_NAME
#define BUILD_NAME "unknown_build"
#endif
#ifndef GIT_SHA
#define GIT_SHA "unknown"
#endif
```

Update the header line:
```c
printf("# build=%s cores=%u baud=1000000 git=%s\n",
       BUILD_NAME, (unsigned)configNUMBER_OF_CORES, GIT_SHA);
```

- [ ] **Step 3: Replace the literal `BUILD,` prefix with `BUILD_NAME` in CSV rows**

Search for `printf("BUILD,` in `src/`. Replace each with `printf("%s,", BUILD_NAME);` followed by the rest of the row, OR change the format string to `printf(BUILD_NAME ",..."` (string-literal concat). Pick whichever is less invasive.

The cleanest change: in each `printf("BUILD,system,...` and `printf("BUILD,micro,...`, change `"BUILD,` to `BUILD_NAME ","` (note the literal-concat). Example:

Before:
```c
printf("BUILD,system,%s,IMU_STREAM,...\n", ...);
```
After:
```c
printf(BUILD_NAME ",system,%s,IMU_STREAM,...\n", ...);
```

Apply to all CSV-emitting `printf`s in `bench_micro.c`, `endpoint_a.c`.

- [ ] **Step 4: Build both, flash one, verify CSV starts with the right build name**

```bash
cmake --build build --target pico_bench_1core pico_bench_2core -j 8
```

Flash `pico_bench_1core.uf2`, capture, verify rows start with `pico_bench_1core,`. Flash `pico_bench_2core.uf2`, capture, verify rows start with `pico_bench_2core,`.

- [ ] **Step 5: Commit**

```bash
git add CMakeLists.txt src/main.c src/bench/bench_micro.c src/app/endpoint_a.c
git commit -m "bench: inject BUILD_NAME and GIT_SHA into CSV output"
```

### Task 12.2: Run final back-to-back benchmark and capture both CSVs

**Files:**
- (no source changes)

- [ ] **Step 1: Capture both runs**

```bash
# Single core
# (BOOTSEL + drag pico_bench_1core.uf2)
screen /dev/tty.usbmodem* 115200 | tee /tmp/bench_1core_$(date +%Y%m%d_%H%M).csv
# wait for "RUN VALID/INVALID" line, then Ctrl-A K

# Dual core
# (BOOTSEL + drag pico_bench_2core.uf2)
screen /dev/tty.usbmodem* 115200 | tee /tmp/bench_2core_$(date +%Y%m%d_%H%M).csv
```

- [ ] **Step 2: Sanity diff**

```bash
awk -F, 'NR>1 {print $4}' /tmp/bench_1core_*.csv | sort -u > /tmp/cells_1core.txt
awk -F, 'NR>1 {print $4}' /tmp/bench_2core_*.csv | sort -u > /tmp/cells_2core.txt
diff /tmp/cells_1core.txt /tmp/cells_2core.txt
```

Expected: empty diff (both builds emit the same set of test cells).

- [ ] **Step 3: Compare microbench numbers**

```bash
awk -F, '$2=="micro" && $3=="proto" && $4=="0x01" {sum+=$7; n++} END {printf "1core proto IMU enc avg = %.0f cycles\n", sum/n}' /tmp/bench_1core_*.csv
awk -F, '$2=="micro" && $3=="proto" && $4=="0x01" {sum+=$7; n++} END {printf "2core proto IMU enc avg = %.0f cycles\n", sum/n}' /tmp/bench_2core_*.csv
```

Expected: very close (within ~5 %) for microbench (single-threaded by construction). Significantly different numbers indicate something is wrong with timing setup.

- [ ] **Step 4: Commit captured results into the repo for reference**

```bash
mkdir -p docs/superpowers/results
cp /tmp/bench_1core_*.csv /tmp/bench_2core_*.csv docs/superpowers/results/
git add docs/superpowers/results/
git commit -m "results: capture initial 1-core and 2-core benchmark CSVs"
```

---

## Self-review

Before handing off, walk through the spec and the plan side-by-side.

**Spec coverage:**
- Hardware setup (one Pico, cross-wired) → Tasks 2.3, 7.3 (jumper instructions in build/flash steps).
- Build matrix (1core/2core, static alloc) → Task 1.6, refined in Task 12.1.
- COBS + CRC16 + 8-byte LE header → Tasks 3.2–3.5.
- Message catalog (10 msg_types) → Tasks 4.1–4.3 (custom), 5.1–5.3 (proto), with parity tests in 5.4.
- Module layout per spec §5 → mirrored exactly across milestones.
- Microbench regime (critical section, DWT, 1000 iter, IMU + varint sweep) → Milestone 6.
- System regimes IMU_STREAM / BLOB_TRANSFER / FULL_DUPLEX / CMD_RTT → Milestones 7, 8, 10, 9 respectively.
- Error counters + SELFCHECK + RUN VALID/INVALID → Milestone 11.
- CSV format with build, regime, format, msg_type, etc. → Milestones 6, 7, 12.
- Host unit tests for COBS/CRC/round-trip → Milestones 3 (CRC, COBS), 4 (custom round-trip), 5 (proto round-trip).
- Baud sweep (115200 / 1M / 3M) per spec §6.3 → Task 12.0.

**Placeholder scan:** none.

**Type consistency:** `endpoint_b_get_stats` signature consistent across milestones; `frame_header_t` field order matches header struct in 3.2; `MSG_TYPE_*` constants used identically in custom and proto codecs.

**Granularity:** every task ends with a commit. ✓

---

## Execution

Plan complete and saved to [docs/superpowers/plans/2026-05-02-pico-protobuf-bench.md](2026-05-02-pico-protobuf-bench.md). Two execution options:

**1. Subagent-Driven (recommended)** — Dispatch a fresh subagent per task, review between tasks, fast iteration.

**2. Inline Execution** — Execute tasks in this session with batch checkpoints.

Which approach?


