#ifndef MSG_PROTO_H
#define MSG_PROTO_H

#include <stdint.h>
#include <stddef.h>

/* Returns wire bytes written / consumed, or -1.
 * `src` and `dst` are pointers to the corresponding nanopb-generated struct
 * (e.g. pb_ImuSample). Empty messages (PING, GET_TELEMETRY) take src=NULL,
 * out_cap=0, and return 0; decode similarly. */
int msg_proto_encode(uint8_t msg_type, const void *src, uint8_t *out, size_t out_cap);
int msg_proto_decode(uint8_t msg_type, const uint8_t *in, size_t in_len, void *dst);

#endif
