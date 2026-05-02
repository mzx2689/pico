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
