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
