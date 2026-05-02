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

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(PICO_BOARD "pico2")
set(PICO_PLATFORM "rp2350")

# FreeRTOS path: prefer vendored submodule
set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/third_party/FreeRTOS-Kernel)
set(FREERTOS_CONFIG_FILE_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}/src/port CACHE STRING "")

include(pico_sdk_import.cmake)
include(FreeRTOS_Kernel_import.cmake)

project(pico_bench C CXX ASM)

pico_sdk_init()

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

set(BENCH_SOURCES
    src/main.c
    src/port/hooks.c
    src/link/uart_link.c
    src/link/framing.c
    src/msg/custom/msg_custom.c
    src/msg/proto/msg_proto.c
    src/msg/msg_dispatch.c
    src/bench/bench_timing.c
    src/bench/bench_micro.c
    src/app/endpoint_a.c
    src/app/endpoint_b.c
    ${PROTO_SRCS}
)

set(BENCH_INCLUDE_DIRS
    src
    src/port
    ${CMAKE_CURRENT_BINARY_DIR}
)

# ---- Single-core target ----
add_executable(pico_bench_1core ${BENCH_SOURCES})
target_include_directories(pico_bench_1core PRIVATE ${BENCH_INCLUDE_DIRS})
target_compile_definitions(pico_bench_1core PRIVATE configNUMBER_OF_CORES=1)
target_link_libraries(pico_bench_1core PRIVATE
    pico_stdlib
    FreeRTOS-Kernel-Static
    hardware_uart
    hardware_dma
    hardware_irq
    nanopb_runtime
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
    hardware_uart
    hardware_dma
    hardware_irq
    nanopb_runtime
)
pico_enable_stdio_usb(pico_bench_2core 1)
pico_enable_stdio_uart(pico_bench_2core 0)
pico_add_extra_outputs(pico_bench_2core)
