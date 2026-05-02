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
