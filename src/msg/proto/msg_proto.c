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
