#include "msg_dispatch.h"
#include "msg/custom/msg_custom.h"
#include "msg/proto/msg_proto.h"

int msg_dispatch_encode(msg_format_t fmt, uint8_t msg_type, const void *src,
                        uint8_t *out, size_t out_cap) {
    return (fmt == MSG_FORMAT_CUSTOM)
        ? msg_custom_encode(msg_type, src, out, out_cap)
        : msg_proto_encode(msg_type, src, out, out_cap);
}

int msg_dispatch_decode(msg_format_t fmt, uint8_t msg_type,
                        const uint8_t *in, size_t in_len, void *dst, size_t dst_cap) {
    if (fmt == MSG_FORMAT_CUSTOM) return msg_custom_decode(msg_type, in, in_len, dst, dst_cap);
    (void)dst_cap; /* proto decode validates internally */
    return msg_proto_decode(msg_type, in, in_len, dst);
}
