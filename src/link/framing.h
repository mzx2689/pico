#ifndef FRAMING_H
#define FRAMING_H

#include <stdint.h>
#include <stddef.h>
#include "frame_header.h"

#define FRAMING_MAX_PAYLOAD 512
/* Worst-case COBS overhead is ceil(N/254)+1; +2 for delimiters; +2 for CRC. */
#define FRAMING_MAX_FRAME   (FRAME_HEADER_SIZE + FRAMING_MAX_PAYLOAD + 2 + ((FRAME_HEADER_SIZE + FRAMING_MAX_PAYLOAD + 2) / 254 + 3))

/* Encode header || payload || CRC16 into a COBS-framed buffer (with leading and trailing 0x00).
 * Returns total bytes written to `out`, or -1 on overflow. */
int framing_encode(const frame_header_t *h,
                   const uint8_t *payload, size_t payload_len,
                   uint8_t *out, size_t out_cap);

/* Decode a COBS-framed buffer (delimiters stripped or included, both fine — function
 * scans for boundaries). Verifies CRC16. On success: fills *h_out, copies payload to
 * `payload_out`, returns payload length; on failure returns -1 (CRC) or -2 (malformed). */
int framing_decode(const uint8_t *frame, size_t frame_len,
                   frame_header_t *h_out,
                   uint8_t *payload_out, size_t payload_cap);

uint16_t framing_crc16_ccitt(const uint8_t *data, size_t len);

#endif
