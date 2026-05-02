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
