# DroneCAN Libraries on Cortex-M0: CPU Cycles, Flash, and RAM

This benchmark compares five DroneCAN configurations on a µCAN USB-CAN adapter (STM32F042, ARM Cortex-M0 at 48 MHz from HSI48, 1 flash wait state, compiled with `-Os`):

- `sfwa-dronecan` generated fast path
- `sfwa-dronecan` table-driven interpreter
- `dronecan_dsdlc` + `libcanard`
- `sfwa-dronecan` compatibility mode (`--dsdlc --canard-shim`)
- `libuavcan`

All five configurations were measured on the same four reference messages. The adapter firmware, benchmark harness, and raw logs are committed on `mucan`'s `bench/dronecan-timing` branch; copies of the raw logs are stored in `stm32f042-mucan/`.

## Measurement Methodology

- **Loopback hardware path.** The bxCAN peripheral operated in silent loopback mode so every frame traversed a hardware transmit mailbox and receive FIFO 0 via `mucan`'s register-level CAN driver.
- **Cycle accounting.** Because the Cortex-M0 lacks a DWT cycle counter, `TIM2` was clocked at the 48 MHz core frequency. Interrupts were disabled during each timed section, the 4-cycle timer-read overhead was subtracted, and CAN bus propagation time was excluded. Reported values are medians of 8 runs. Execution time was deterministic across iterations except on the first receive iteration of a transfer, where receiver session initialization can increase latency (up to 2x for single-frame transfers in `libcanard`).
- **Metric definitions.** **Receive** spans reading frames from FIFO 0 through delivering the decoded struct to the application callback. **Receive latency** measures only the interval from reading the final frame from FIFO 0 to delivering the decoded struct. **Transmit** spans encoding the application struct through loading all frames into bxCAN transmit mailboxes.
- **Correctness check.** Every iteration re-encoded the received message and verified byte equality against the transmitted payload. All runs passed across all libraries.
- **Build configurations.**
  - `sfwa-dronecan` (fast path and interpreter): generated for classic CAN (frame format fixed at compile time), compiled with `-std=gnu11`.
  - `dronecan_dsdlc` + `libcanard`: default `libcanard` build (no CAN FD, transmit deadlines, or redundant interfaces) with `dronecan_dsdlc` generated codecs.
  - `sfwa-dronecan` `libcanard` shim: identical adapter source to the `libcanard` build, linked against `sfwa-dronecan` generated with `--dsdlc --canard-shim` and 1,024-byte arenas.
  - `libuavcan`: built with `UAVCAN_TINY`, exceptions disabled, and RTTI disabled. Because `uavcan::Node` exceeds STM32F042 memory limits, messages were driven directly via `TransferSender` (with automatic transfer IDs) and `TransferListener` (decoding through `ScalarCodec`).
  - Each library was built as a standalone firmware image. Unused USB TX and CAN RX ring buffers in `mucan` were reduced identically across all images to fit within STM32F042 SRAM.

Reference messages: `uavcan.protocol.NodeStatus` (7 bytes, 1 frame), `uavcan.equipment.esc.RawCommand` with 8 commands (14 bytes, 3 frames), `uavcan.equipment.gnss.Fix2` (62 bytes, 10 frames), and `uavcan.protocol.debug.LogMessage` with 90 characters (91 bytes, 14 frames).

## CPU Execution Time

### Receive: FIFO Read to Decoded Struct, Total CPU (cycles, µs at 48 MHz)

| Message | sfwa-dronecan fast path | sfwa-dronecan interpreter | dsdlc + libcanard | sfwa-dronecan libcanard shim | libuavcan |
| --- | --- | --- | --- | --- | --- |
| NodeStatus | 991 (21 µs) | 6,379 (133 µs) | 3,216 (67 µs) | 1,741 (36 µs) | 7,397 (154 µs) |
| esc.RawCommand x8 | 4,455 (93 µs) | 9,912 (206 µs) | 11,431 (238 µs) | 6,220 (130 µs) | 25,328 (528 µs) |
| gnss.Fix2 | 13,263 (276 µs) | 27,752 (578 µs) | 37,388 (779 µs) | 17,773 (370 µs) | 107,451 (2239 µs) |
| LogMessage 90ch | 17,436 (363 µs) | 44,489 (927 µs) | 76,064 (1585 µs) | 23,419 (488 µs) | 241,420 (5030 µs) |

### Receive Latency: Final Frame in FIFO to Decoded Struct (cycles, µs at 48 MHz)

| Message | sfwa-dronecan fast path | sfwa-dronecan interpreter | dsdlc + libcanard | sfwa-dronecan libcanard shim | libuavcan |
| --- | --- | --- | --- | --- | --- |
| NodeStatus | 930 (19 µs) | 6,319 (132 µs) | 3,157 (66 µs) | 1,647 (34 µs) | 6,300 (131 µs) |
| esc.RawCommand x8 | 2,270 (47 µs) | 7,728 (161 µs) | 6,520 (136 µs) | 3,175 (66 µs) | 13,744 (286 µs) |
| gnss.Fix2 | 3,306 (69 µs) | 17,796 (371 µs) | 18,992 (396 µs) | 4,987 (104 µs) | 57,283 (1193 µs) |
| LogMessage 90ch | 2,694 (56 µs) | 29,748 (620 µs) | 49,715 (1036 µs) | 4,932 (103 µs) | 166,115 (3461 µs) |

### Transmit: Struct to Mailboxes Loaded, Total CPU (cycles, µs at 48 MHz)

| Message | sfwa-dronecan fast path | sfwa-dronecan interpreter | dsdlc + libcanard | sfwa-dronecan libcanard shim | libuavcan |
| --- | --- | --- | --- | --- | --- |
| NodeStatus | 1,726 (36 µs) | 7,511 (156 µs) | 3,542 (74 µs) | 2,512 (52 µs) | 6,183 (129 µs) |
| esc.RawCommand x8 | 4,988 (104 µs) | 10,701 (223 µs) | 10,978 (229 µs) | 6,196 (129 µs) | 16,378 (341 µs) |
| gnss.Fix2 | 13,540 (282 µs) | 28,314 (590 µs) | 36,260 (755 µs) | 16,247 (338 µs) | 56,007 (1167 µs) |
| LogMessage 90ch | 16,760 (349 µs) | 50,047 (1043 µs) | 60,687 (1264 µs) | 20,306 (423 µs) | 85,123 (1773 µs) |

### Stage Breakdown (median cycles)

| Message | Library | Encode | Enqueue | Dequeue | Mailbox load | FIFO read | Transport receive | Decode |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| NodeStatus | sfwa-dronecan fast path | 129 | 1,080 | 470 | 47 | 83 | 799 | 109 |
| NodeStatus | sfwa-dronecan interpreter | 5,914 | 1,080 | 470 | 47 | 83 | 798 | 5,498 |
| NodeStatus | dsdlc + libcanard | 2,011 | 1,263 | 221 | 47 | 83 | 894 | 2,239 |
| NodeStatus | sfwa-dronecan libcanard shim | 132 | 1,664 | 669 | 47 | 83 | 1,542 | 116 |
| NodeStatus | libuavcan | 2,034 | 3,902 | 200 | 47 | 83 | 5,358 | 1,956 |
| esc.RawCommand x8 | sfwa-dronecan fast path | 1,340 | 2,097 | 1,410 | 141 | 249 | 3,016 | 1,190 |
| esc.RawCommand x8 | sfwa-dronecan interpreter | 7,053 | 2,097 | 1,410 | 141 | 249 | 3,015 | 6,648 |
| esc.RawCommand x8 | dsdlc + libcanard | 4,495 | 5,679 | 663 | 141 | 249 | 5,710 | 5,472 |
| esc.RawCommand x8 | sfwa-dronecan libcanard shim | 1,343 | 2,705 | 2,007 | 141 | 249 | 4,779 | 1,192 |
| esc.RawCommand x8 | libuavcan | 4,216 | 11,421 | 600 | 141 | 249 | 18,456 | 6,623 |
| gnss.Fix2 | sfwa-dronecan fast path | 2,617 | 5,753 | 4,700 | 470 | 830 | 10,190 | 2,243 |
| gnss.Fix2 | sfwa-dronecan interpreter | 17,391 | 5,753 | 4,700 | 470 | 830 | 10,189 | 16,733 |
| gnss.Fix2 | dsdlc + libcanard | 15,336 | 18,244 | 2,210 | 470 | 830 | 18,417 | 18,141 |
| gnss.Fix2 | sfwa-dronecan libcanard shim | 2,622 | 6,465 | 6,690 | 470 | 830 | 14,696 | 2,247 |
| gnss.Fix2 | libuavcan | 16,027 | 37,510 | 2,000 | 470 | 830 | 67,571 | 39,050 |
| LogMessage 90ch | sfwa-dronecan fast path | 1,587 | 7,935 | 6,580 | 658 | 1,162 | 14,718 | 1,556 |
| LogMessage 90ch | sfwa-dronecan interpreter | 34,874 | 7,935 | 6,580 | 658 | 1,162 | 14,717 | 28,610 |
| LogMessage 90ch | dsdlc + libcanard | 30,127 | 26,808 | 3,094 | 658 | 1,162 | 26,184 | 48,718 |
| LogMessage 90ch | sfwa-dronecan libcanard shim | 1,588 | 8,694 | 9,366 | 658 | 1,162 | 20,693 | 1,564 |
| LogMessage 90ch | libuavcan | 28,945 | 52,720 | 2,800 | 658 | 1,162 | 101,102 | 139,156 |

## Flash Footprint

Flash cost is computed by subtracting a baseline image (`mucan` plus the benchmark harness and a no-op adapter) and attributing retained ELF sections from the linker map to four categories:

- **Transport**: frame segmentation, transfer reassembly, and queue management. For the compatibility shim, this includes the 960-byte `libcanard` API layer (`canard*` wrappers and payload gather logic).
- **Codecs**: per-type encoders and decoders, bit-level I/O, and IEEE 754 binary16 conversion. In the interpreter build, this column contains only the shared bit I/O and binary16 routines.
- **Interpreter**: `sfwa-dronecan`'s bytecode/table interpreter, schema blob, and struct offset tables.
- **C runtime added**: `libgcc` and `libc` helper functions linked beyond the baseline (software floating-point, integer division, `memcpy`/`memset`).
- **Adapter glue**: benchmark-specific integration code between the harness and each library API.

| Library | Transport | Codecs | Interpreter | C runtime added | **Library total** | Adapter glue | Image | Image − baseline |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| sfwa-dronecan fast path | 3,064 | 2,740 | — | 128 | **5,932** | 904 | 21,372 | 6,876 |
| sfwa-dronecan interpreter | 3,064 | 558 | 3,262 | 176 | **7,060** | 876 | 22,468 | 7,972 |
| dsdlc + libcanard | 3,766 | 1,808 | — | 1,864 | **7,438** | 944 | 22,910 | 8,414 |
| sfwa-dronecan libcanard shim | 4,736 | 2,771 | — | 152 | **7,659** | 989 | 23,188 | 8,692 |
| libuavcan | 8,222 | 2,878 | — | 2,228 | **13,328** | 3,583 | 31,436 | 16,940 |

All values are in bytes. The baseline image occupies 14,496 bytes of the STM32F042's 32,768 bytes of flash.

- **C runtime helpers.** `sfwa-dronecan` links only 64-bit shift/multiply helpers (for 64-bit fields in `gnss.Fix2`) and `memcpy`/`memset`; its binary16 conversion uses integer arithmetic only. `libcanard` links software floating-point helpers (for binary16 conversion) and signed division. `libuavcan` links software floating-point helpers and 64-bit division.
- **`libuavcan` attribution.** `libuavcan`'s adapter includes the mandatory `ICanDriver` and `ISystemClock` port classes, as well as decode logic inlined into listener instantiations. Its codec column is therefore understated; **Library total + Adapter glue** is the appropriate comparison. Linker string-table merging also folds `libuavcan`'s type-name strings into another object's `.rodata` section, reducing the total image delta by approximately 130 bytes relative to the column sum.

## RAM and Stack Usage

Static RAM is divided into library-owned state (node instances, arenas/pools, transfer ID tables, listeners, dispatchers, and driver objects) and application message structs/buffers (held constant by the harness across libraries). Because dynamic pools were provisioned with headroom for benchmarking, the table reports both configured pool sizes and measured on-target peak utilization, along with the minimum library RAM required when pools are sized to that peak.

Stack depth was measured via stack watermark painting prior to each run, reporting the maximum stack extent below the harness's run frame. The baseline stack depth of 48 bytes accounts for the harness, register-level driver routines, and the `SysTick` interrupt handler.

| Library | Library state, as configured | Pool peak / configured | **Library state needed** | Library stack | Application message buffers |
| --- | --- | --- | --- | --- | --- |
| sfwa-dronecan fast path | 1,376 | 1,112 / 1,144 | **1,344** | 324 | 1,284 |
| sfwa-dronecan interpreter | 1,376 | 1,112 / 1,144 | **1,344** | 716 | 1,284 |
| dsdlc + libcanard | 988 | 672 / 896 | **764** | 344 | 1,280 |
| sfwa-dronecan libcanard shim | 2,484 | 1,368 / 2,048 | **1,804** | 404 | 1,280 |
| libuavcan | 2,295 | 504 / 1,120 | **1,679** | 872 | 1,180 |

All values are in bytes. The STM32F042 provides 6,144 bytes of SRAM; `mucan` occupies 1,181 bytes (with reduced rings) and the harness occupies 356 bytes.

- **Static arena vs. dynamic block pool.** Native `sfwa-dronecan` pre-allocates each subscription's reassembly buffer and every transmit-queue entry at initialization (`dc_node_arena_size()` computes the exact byte count), eliminating pool sizing and runtime exhaustion under burst traffic. In this benchmark, the arena holds the maximum payload sizes of the four subscribed messages plus 14 queued transmit frames. `libcanard` and `libuavcan` share a dynamic block pool, which uses less SRAM for sequential workloads but can exhaust memory under concurrent load. The `sfwa-dronecan` `libcanard` shim adopts `libcanard`'s shared-pool model (storing transmit frames, receive sessions, and reassembly chains in fixed-size blocks plus a single contiguous delivery buffer), accepting any transfer admitted by `should_accept`; its larger block size relative to `libcanard`'s 32-byte blocks explains its higher peak RAM.
- **`libuavcan` driver transmit ring.** `libuavcan` passes frames directly to the CAN driver interface without an internal transmit queue, so its driver object includes a 16-frame transmit ring.
- **Interpreter stack depth.** The interpreter's larger stack footprint reflects its explicit nesting-frame stack (one stack frame entry per compound nesting level).
