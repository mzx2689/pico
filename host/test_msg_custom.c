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
