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

add_executable(test_cobs test_cobs.c unity.c)
target_link_libraries(test_cobs PRIVATE framing_lib)
add_test(NAME test_cobs COMMAND test_cobs)

add_library(msg_custom_lib STATIC ../src/msg/custom/msg_custom.c)
target_include_directories(msg_custom_lib PUBLIC ../src/msg/custom)

add_executable(test_msg_custom test_msg_custom.c unity.c)
target_link_libraries(test_msg_custom PRIVATE msg_custom_lib)
add_test(NAME test_msg_custom COMMAND test_msg_custom)
