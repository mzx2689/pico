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
