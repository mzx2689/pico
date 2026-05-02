#ifndef FRAME_HEADER_H
#define FRAME_HEADER_H

#include <stdint.h>
#include <stddef.h>

#define FRAME_HEADER_SIZE  8
#define FRAME_FLAG_PROTOBUF 0x01

typedef struct {
    uint8_t  msg_type;
    uint8_t  flags;
    uint16_t msg_id;
    uint16_t seq;
    uint16_t payload_len;
} frame_header_t;

static inline void frame_header_pack(const frame_header_t *h, uint8_t out[FRAME_HEADER_SIZE]) {
    out[0] = h->msg_type;
    out[1] = h->flags;
    out[2] = (uint8_t)(h->msg_id);
    out[3] = (uint8_t)(h->msg_id >> 8);
    out[4] = (uint8_t)(h->seq);
    out[5] = (uint8_t)(h->seq >> 8);
    out[6] = (uint8_t)(h->payload_len);
    out[7] = (uint8_t)(h->payload_len >> 8);
}

static inline void frame_header_unpack(const uint8_t in[FRAME_HEADER_SIZE], frame_header_t *h) {
    h->msg_type    = in[0];
    h->flags       = in[1];
    h->msg_id      = (uint16_t)in[2] | ((uint16_t)in[3] << 8);
    h->seq         = (uint16_t)in[4] | ((uint16_t)in[5] << 8);
    h->payload_len = (uint16_t)in[6] | ((uint16_t)in[7] << 8);
}

#endif
