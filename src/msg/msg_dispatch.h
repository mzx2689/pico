#ifndef MSG_DISPATCH_H
#define MSG_DISPATCH_H

#include <stdint.h>
#include <stddef.h>

typedef enum {
    MSG_FORMAT_CUSTOM = 0,
    MSG_FORMAT_PROTO  = 1,
} msg_format_t;

int msg_dispatch_encode(msg_format_t fmt, uint8_t msg_type, const void *src,
                        uint8_t *out, size_t out_cap);
int msg_dispatch_decode(msg_format_t fmt, uint8_t msg_type,
                        const uint8_t *in, size_t in_len, void *dst, size_t dst_cap);

#endif
