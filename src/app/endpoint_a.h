#ifndef ENDPOINT_A_H
#define ENDPOINT_A_H

#include <stdint.h>
#include "msg/msg_dispatch.h"

/* Run an IMU stream test: send N frames at the requested period (microseconds),
 * then collect endpoint_b stats and emit a CSV summary row. */
void endpoint_a_run_imu_stream(msg_format_t fmt, uint32_t n_frames, uint32_t period_us);

/* Initial handshake: ping endpoint_b until it answers. Call once after init. */
int endpoint_a_handshake(uint32_t timeout_ms);

void endpoint_a_start(void);

#endif
