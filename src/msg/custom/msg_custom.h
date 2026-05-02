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
