#include "framing.h"
#include <string.h>

uint16_t framing_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* COBS encode: input length N produces output length N + ceil(N/254) + 1 (no delimiters). */
static int cobs_encode(const uint8_t *src, size_t n, uint8_t *dst, size_t dst_cap) {
    if (dst_cap < n + n / 254 + 2) return -1;
    size_t code_idx = 0, dst_idx = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < n; i++) {
        if (src[i] == 0) {
            dst[code_idx] = code;
            code_idx = dst_idx++;
            code = 1;
        } else {
            dst[dst_idx++] = src[i];
            code++;
            if (code == 0xFF) {
                dst[code_idx] = code;
                code_idx = dst_idx++;
                code = 1;
            }
        }
    }
    dst[code_idx] = code;
    return (int)dst_idx;
}

/* COBS decode: scans up to first 0x00 (or end of buffer). Writes raw bytes to dst.
 * Returns decoded length or -1 on malformed input. */
static int cobs_decode(const uint8_t *src, size_t n, uint8_t *dst, size_t dst_cap) {
    size_t s = 0, d = 0;
    while (s < n) {
        uint8_t code = src[s++];
        if (code == 0) break;
        for (uint8_t i = 1; i < code; i++) {
            if (s >= n) return -1;
            if (d >= dst_cap) return -1;
            dst[d++] = src[s++];
        }
        if (code < 0xFF && s < n) {
            if (d >= dst_cap) return -1;
            dst[d++] = 0;
        }
    }
    /* No trailing-zero trim: the per-block implicit zero append is correctly suppressed
     * for the final block (s == n), so dst already holds exactly the original payload. */
    return (int)d;
}

int framing_encode(const frame_header_t *h,
                   const uint8_t *payload, size_t payload_len,
                   uint8_t *out, size_t out_cap) {
    if (payload_len > FRAMING_MAX_PAYLOAD) return -1;
    uint8_t inner[FRAME_HEADER_SIZE + FRAMING_MAX_PAYLOAD + 2];
    frame_header_t hh = *h;
    hh.payload_len = (uint16_t)payload_len;
    frame_header_pack(&hh, inner);
    if (payload_len) memcpy(inner + FRAME_HEADER_SIZE, payload, payload_len);
    uint16_t crc = framing_crc16_ccitt(inner, FRAME_HEADER_SIZE + payload_len);
    inner[FRAME_HEADER_SIZE + payload_len + 0] = (uint8_t)crc;
    inner[FRAME_HEADER_SIZE + payload_len + 1] = (uint8_t)(crc >> 8);

    if (out_cap < 1) return -1;
    out[0] = 0x00;
    int enc = cobs_encode(inner, FRAME_HEADER_SIZE + payload_len + 2, out + 1, out_cap - 2);
    if (enc < 0) return -1;
    out[1 + enc] = 0x00;
    return 1 + enc + 1;
}

int framing_decode(const uint8_t *frame, size_t frame_len,
                   frame_header_t *h_out,
                   uint8_t *payload_out, size_t payload_cap) {
    /* Skip leading 0x00s and find body. */
    size_t s = 0;
    while (s < frame_len && frame[s] == 0) s++;
    size_t e = s;
    while (e < frame_len && frame[e] != 0) e++;
    if (e - s < FRAME_HEADER_SIZE + 2) return -2;

    uint8_t inner[FRAME_HEADER_SIZE + FRAMING_MAX_PAYLOAD + 2];
    int dec = cobs_decode(frame + s, e - s, inner, sizeof inner);
    if (dec < 0) return -2;
    if ((size_t)dec < FRAME_HEADER_SIZE + 2) return -2;

    frame_header_unpack(inner, h_out);
    if ((size_t)dec != FRAME_HEADER_SIZE + h_out->payload_len + 2) return -2;
    if (h_out->payload_len > payload_cap) return -2;

    uint16_t want = (uint16_t)inner[FRAME_HEADER_SIZE + h_out->payload_len]
                  | ((uint16_t)inner[FRAME_HEADER_SIZE + h_out->payload_len + 1] << 8);
    uint16_t got  = framing_crc16_ccitt(inner, FRAME_HEADER_SIZE + h_out->payload_len);
    if (got != want) return -1;

    if (h_out->payload_len) memcpy(payload_out, inner + FRAME_HEADER_SIZE, h_out->payload_len);
    return (int)h_out->payload_len;
}
