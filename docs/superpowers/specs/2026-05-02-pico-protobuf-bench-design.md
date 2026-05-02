# Pico 2 Protobuf vs Custom-Struct UART Benchmark — Design

**Date:** 2026-05-02
**Target hardware:** Raspberry Pi Pico 2 (RP2350, dual Cortex-M33)
**Status:** Approved design — ready for implementation plan

## 1. Goal

Quantify the cost and benefit of using **nanopb protobuf** versus a **packed custom C struct** for serialised UART communication on an RP2350. Produce comparable numbers across:

- Encode CPU cycles
- Decode CPU cycles
- Wire-byte count
- End-to-end latency over a real UART
- Throughput under sustained load
- Behaviour under simultaneous full-duplex traffic
- Single-core vs dual-core (FreeRTOS SMP) builds

The deliverable is a reproducible firmware that emits CSV results over USB CDC plus host-side tooling for offline analysis.

## 2. Hardware setup

**One Pico 2** with both PL011 UARTs **physically cross-wired**:

- UART0 TX → UART1 RX
- UART1 TX → UART0 RX
- Common ground (already shared on a single board)

USB CDC is reserved exclusively for CSV output and is **never** part of the comm path under test.

Two logical endpoints A and B run on the same chip; they communicate exclusively through the cross-wired UARTs.

## 3. Build matrix

Single source tree, two CMake executable targets — same `.c` files, different compile definitions. Mirrors the `hello_freertos_one_core` / `hello_freertos_two_cores` pattern from pico-examples.

| Target | `configNUMBER_OF_CORES` | Endpoint A | Endpoint B | UART ISRs |
|---|---|---|---|---|
| `pico_bench_1core` | 1 | core 0 | core 0 | core 0 |
| `pico_bench_2core` | 2 | core 0 (pinned) | core 1 (pinned) | UART0 IRQ on core 0, UART1 IRQ on core 1 |

Static FreeRTOS allocation (`FreeRTOS-Kernel-Static`, `configSUPPORT_STATIC_ALLOCATION=1`, `configSUPPORT_DYNAMIC_ALLOCATION=0`) — eliminates heap variance from numbers and matches embedded best practice.

Both binaries flash to the same board; the bench operator switches by reflashing. Each CSV header line records which build produced it.

## 4. Wire protocol

One framing layer is shared by both protobuf and custom-struct paths so the comparison isolates the *payload* format.

### 4.1 Frame layout

```
[ 0x00 ][ COBS( header || payload || CRC16 ) ][ 0x00 ]
```

- **COBS** framing (Consistent Overhead Byte Stuffing): single 0x00 delimiter, ≤ 0.4 % overhead. Decodes byte-by-byte in the RX ISR straight into a FreeRTOS `StreamBuffer`.
- **CRC16-CCITT** (poly 0x1021, init 0xFFFF, no reflection, no XOR-out) over `header || payload`. Software, 256-byte LUT.

### 4.2 Frame header (8 bytes, little-endian)

```c
struct frame_header {
    uint8_t  msg_type;     // see message catalog
    uint8_t  flags;        // bit 0: payload is protobuf; bits 1..7: reserved (zero)
    uint16_t msg_id;       // request/response correlation
    uint16_t seq;          // monotonic per direction; gap = drop
    uint16_t payload_len;
};
```

`flags.bit0` lets protobuf and custom payloads interleave on the same wire during a single test run, so timing conditions are identical.

### 4.3 Message catalog

| `msg_type` | name | direction | payload sketch |
|---|---|---|---|
| 0x01 | `IMU_SAMPLE` | A→B | 9× int16 + u32 timestamp (high-frequency dense) |
| 0x02 | `VARINT_PROBE` | A→B | one int field, value swept across the int32 dynamic range |
| 0x10 | `CMD_PING` | A→B | empty |
| 0x11 | `CMD_SET_PARAM` | A→B | u8 id + variable value (oneof in proto, tagged union in custom) |
| 0x12 | `CMD_GET_TELEMETRY` | A→B | empty |
| 0x13 | `CMD_REBOOT` | A→B | u32 magic |
| 0x40 | `BLOB_BEGIN` | A→B | u16 stream_id, u32 total_len, u16 part_count |
| 0x41 | `BLOB_CHUNK` | A→B | u16 stream_id, u16 idx, raw bytes |
| 0x42 | `BLOB_END` | A→B | u16 stream_id, u32 crc32 |
| 0x80 | `RESP` | B→A | matches `msg_id`, status + optional value |

For the protobuf path the payload is a nanopb-generated message; the custom path is a packed C struct. Both encode through the same framing layer.

## 5. Module layout

```
src/
  main.c                      // entry, FreeRTOS bring-up, task creation
  bench/
    bench_runner.c/.h         // sweep: {format × msg_type × value × baud × N}, emits CSV
    bench_timing.c/.h         // DWT cycle counter, time_us_64 wrappers, p50/p99 stats
    bench_micro.c             // critical-section encode/decode microbench
  link/
    uart_link.c/.h            // per-UART driver: DMA TX, IRQ RX → StreamBuffer
    framing.c/.h              // COBS encode/decode (streaming), CRC16
    frame_header.h            // struct + helpers
  msg/
    msg_dispatch.c/.h         // msg_type → encode/decode fn pointer table
    custom/
      msg_custom.h            // packed structs per msg_type
      msg_custom.c            // encode/decode + length helpers
    proto/
      messages.proto          // nanopb-compiled
      msg_proto.c/.h          // thin wrappers around generated pb_encode/pb_decode
  app/
    endpoint_a.c              // TX side: drives the test plan
    endpoint_b.c              // RX side: validates frames, sends RESP
    blob_source.c             // deterministic xorshift PRNG payload generator
  port/
    FreeRTOSConfig.h          // SMP-aware, static alloc
    hooks.c                   // malloc-failed, stack-overflow, idle, tick
third_party/                  // git submodules
  nanopb/
  FreeRTOS-Kernel/
host/                         // native macOS build for codec unit tests
  test_cobs.c
  test_crc16.c
  test_framing_roundtrip.c
docs/superpowers/specs/
  2026-05-02-pico-protobuf-bench-design.md
```

### 5.1 Boundary rules

- `link/` knows nothing about message formats — only frames of bytes.
- `msg/custom/` and `msg/proto/` expose the *same* function-pointer signature: `int encode(const void *src, uint8_t *out, size_t cap)` and `int decode(const uint8_t *in, size_t len, void *dst)`. `msg_dispatch` picks the table by `flags.bit0`.
- `bench/` knows nothing about UART specifics — calls `link_send_frame()` / `link_recv_frame()`.
- `app/` is thin: endpoint A loops over the test plan from `bench_runner`; endpoint B is a passive responder.
- `port/` is the only place RTOS config and hardware hooks live.

### 5.2 Third-party

- `nanopb` and `FreeRTOS-Kernel` are git submodules under `third_party/`.
- `nanopb/extra/FindNanopb.cmake` is used to invoke `protoc` at build time.
- `FreeRTOS_Kernel_import.cmake` from pico-examples is copied verbatim and adjusted.

### 5.3 Host tests

Same `framing.c`, `msg_custom.c`, and `msg_proto.c` compile as a native macOS binary. CMake adds a `host/` build target invoked by `ctest`. Catches encoder/decoder bugs before they hit the chip.

## 6. Measurement strategy

Two distinct regimes, run from the same firmware (selected by `bench_runner` mode flag).

### 6.1 Regime 1 — Microbench (format-only, fair head-to-head)

Run on core 0 with no preemption and no IRQs:

```c
taskENTER_CRITICAL();
DWT->CYCCNT = 0;
encode(src, buf, cap);
cycles_enc = DWT->CYCCNT;
DWT->CYCCNT = 0;
decode(buf, len, dst);
cycles_dec = DWT->CYCCNT;
taskEXIT_CRITICAL();
```

- 1000 iterations per cell. Report mean / p50 / p99 / max in CPU cycles. At 150 MHz, 1 cycle = 6.67 ns.
- Wire-byte count captured once per `(format, msg_type, value)` (deterministic).
- This is the apples-to-apples nanopb vs struct comparison. **No UART, no RTOS overhead in the timed window.**

### 6.2 Regime 2 — System bench (end-to-end, realistic)

Full stack: A encodes → frames → DMA-TX out UART → wire → IRQ-RX in → COBS-decode → CRC-verify → deframe → decode → app callback. Sub-tests:

| Sub-test | Measures | Setup |
|---|---|---|
| `IMU_STREAM` | sustained throughput, RX inter-arrival jitter | A sends `IMU_SAMPLE` at fixed rate, B drains; record achieved rate |
| `BLOB_TRANSFER` | bulk throughput | A sends 64 KB blob in 1 KB chunks; record bytes/sec, total time |
| `FULL_DUPLEX` | contention, dropped frames | A streams IMU uplink while B streams commands downlink concurrently for 10 s |
| `CMD_RTT` | request/response latency | A sends `CMD_PING`, awaits `RESP` matching `msg_id`; report p50/p99 RTT |

Timing source: `time_us_64()` (1 µs resolution from RP2350 system timer), captured at:

- `t_enc_start` (before encode)
- `t_tx_start` (UART DMA submit)
- `t_rx_complete` (last byte of frame received, in RX ISR via timestamp queue)
- `t_dec_done` (after decode in B's task)

End-to-end latency = `t_dec_done − t_enc_start`. Reported per message; aggregated as p50 / p99 over the run.

### 6.3 Baud sweep

Each system-bench sub-test runs at **115 200, 1 000 000, 3 000 000** baud. Below ≈1 Mbaud, wire time dominates; above, encode/decode and IRQ overhead become visible. Three points are enough to see the regime change.

### 6.4 Determinism

- `bench_runner` warms the instruction cache (one untimed dry run per cell) before timed iterations.
- Blob payloads come from a seeded xorshift PRNG so runs are bit-reproducible.
- Single-core build pins the timed task at the highest priority and yields with `vTaskDelay` between cells to let `IDLE` run.

### 6.5 CSV output

USB CDC stdio (separate from the test UARTs). Format:

```
build,regime,format,msg_type,value,iter,cycles_enc,cycles_dec,wire_bytes,e2e_us,rx_jitter_us
pico_bench_2core,micro,proto,IMU_SAMPLE,-,0,1842,2103,21,,
pico_bench_2core,system,proto,IMU_SAMPLE,-,0,,,21,87,2
...
```

Header line records: git SHA, baud, `configNUMBER_OF_CORES`, build flags. Pipe to a file from the host; analyse offline.

CSV emission is itself a workload running on the chip, but it is **not** part of the communication under test — it goes out over USB CDC, never over the benchmark UARTs, and never inside a timing window.

## 7. Error handling

Embedded benchmarks must not silently produce wrong numbers. Every error mode increments a counter that is printed at the end of each test cell as a CSV trailer line. **A run with any nonzero error counter is flagged invalid in the report header.**

| Failure | Detection | Response |
|---|---|---|
| CRC mismatch on RX | `framing.c` after deframe | `crc_errors++`; drop frame |
| COBS decode error (malformed frame) | `framing.c` | `frame_errors++`; flush to next 0x00 |
| Sequence gap | `endpoint_b` checks `seq` | `dropped_frames++`; record gap |
| `msg_id` not matching outstanding request | `endpoint_a` RESP handler | `orphan_resp++`; ignore |
| Encode buffer overflow | `encode()` returns negative | `configASSERT` — bench buffers must be sized correctly; this is a bug, not runtime |
| RX `StreamBuffer` full (RX faster than consumer) | UART IRQ | `rx_overrun++`; drop incoming byte |
| Decode failure (proto malformed) | `pb_decode` returns false | `decode_errors++`; do NOT crash |
| Stack overflow | FreeRTOS hook | `panic()` with task name; bench run is invalid |
| `malloc` failure | static allocation, so N/A | — |

### 7.1 Bench correctness self-check

Before each timed iteration, decode the just-encoded buffer locally and `memcmp` against the source struct. Mismatch → `configASSERT`. Costs nothing at run-time (the dry-run timing is thrown away) and catches encoder bugs that would silently make protobuf "look fast" because it's emitting garbage.

## 8. Test strategy

Three layers, in order of cost-to-run.

### 8.1 Host unit tests (`host/`, runs on macOS, `ctest`)

- `test_cobs.c` — encode/decode round-trip on random buffers (seeded PRNG fuzz), known vectors, edge cases (empty, all-zero, all-nonzero, 254-byte boundary).
- `test_crc16.c` — known vectors (CCITT-FALSE of "123456789" = 0x29B1).
- `test_framing_roundtrip.c` — full frame encode → decode → struct equality, every `msg_type`, both formats.

### 8.2 On-target smoke test

Separate small binary that brings up FreeRTOS, both UARTs, and exchanges a few `CMD_PING` frames between A and B, printing OK/FAIL via USB CDC. Confirms wiring before a benchmark run.

### 8.3 Bench runs themselves

- Each run is preceded by a 1-second inline self-check phase, then prints `SELFCHECK OK` before any timed cells.
- Run twice back-to-back; if numbers diverge > 5 % on any p50, flag the run.

## 9. Out of scope (explicit non-goals)

- **No retransmit** on CRC error. This is a benchmark, not a reliable transport. Errors are observed, not corrected.
- **No flow control** (RTS/CTS). Bench-controlled rate; if RX overrun happens, the test cell is invalid.
- **No mutex around CSV stdio.** Only endpoint A logs; endpoint B's stats reach A through a FreeRTOS queue.
- **No host-side analysis tooling beyond CSV emission.** Plotting and reporting are offline / out of repo.
- **No second-board / two-Pico configuration.** Single-board cross-wired only.
- **No PIO-based custom UART** — PL011 hardware UARTs only, so the wire layer matches typical embedded use.

## 10. Implementation milestones (commit cadence)

Per project convention, each of these is a discrete commit:

1. CMake + FreeRTOS-Kernel submodule + single/dual-core targets that blink an LED from a task.
2. `uart_link` driver: DMA TX, IRQ RX, host-side smoke test.
3. `framing.c`: COBS + CRC16 + header, host unit tests passing.
4. `msg_custom`: packed structs and codecs for all `msg_type`s.
5. nanopb submodule + `messages.proto` + `msg_proto` codecs, host round-trip tests passing.
6. `bench_micro`: critical-section microbench harness, CSV output.
7. `bench_runner` system regime: `IMU_STREAM`.
8. `bench_runner` system regime: `BLOB_TRANSFER`.
9. `bench_runner` system regime: `CMD_RTT`.
10. `bench_runner` system regime: `FULL_DUPLEX` (runs in both builds; the single-core vs dual-core delta is itself the result).
11. End-of-cell error counters and `SELFCHECK` gating.
12. Final pass: ensure both `pico_bench_1core` and `pico_bench_2core` produce comparable CSV.
