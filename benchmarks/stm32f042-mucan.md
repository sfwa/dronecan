# DroneCAN libraries on a Cortex-M0: speed, flash and RAM

Measured on a µCAN USB-CAN adapter (STM32F042, Cortex-M0 at 48 MHz from HSI48, one flash wait state, `-Os`), comparing sfwa-dronecan (generated fast path, and the interpreter), dronecan_dsdlc + libcanard, and libuavcan on the same four reference messages. The adapter firmware, the throwaway harness and the raw output are on mucan's `bench/dronecan-timing` branch; the raw output is also in `stm32f042-mucan/` next to this file.

## Method

- **Real frames.** bxCAN runs in silent loopback, so every frame goes through a transmit mailbox and receive FIFO 0, and the driver steps are mucan's own register code.
- **Cycles.** TIM2 runs at the core clock (the Cortex-M0 has no DWT cycle counter). Interrupts are off inside each timed region; the 4-cycle cost of a timer read is subtracted; time on the wire is not counted. Medians of 8 runs. Most steps take exactly the same cycles every run; the first run of a message can be slower on receive (up to 2x for libcanard's single frame) while the receiver sets up its session.
- **Receive** runs from reading a frame out of the FIFO to the decoded struct in the application's callback; **latency** is the part after the last frame arrives. **Transmit** runs from the application's struct to every frame loaded into a mailbox.
- **Correctness.** Every run re-encodes the received message and compares it with the bytes sent; all runs of all libraries pass.
- **Configurations.** sfwa-dronecan generated for classic CAN (frame format fixed at build time), `-std=gnu11`. libcanard with its defaults (no CAN FD, deadlines or multiple interfaces) and dsdlc's generated code. libuavcan with `UAVCAN_TINY`, no exceptions or RTTI, driven as `Node` drives it (`TransferSender` with automatic transfer IDs, `TransferListener` decoding through `ScalarCodec`) without `Node` itself, which does not fit. One image per library; mucan's USB transmit and CAN receive rings were shrunk in every image to make room (the bench uses neither).

Messages: NodeStatus (7 bytes, 1 frame), esc.RawCommand with 8 commands (14 bytes, 3 frames), gnss.Fix2 (62 bytes, 10 frames), debug.LogMessage with 90 characters (91 bytes, 14 frames).

## Speed

### Receive: FIFO read to decoded struct, total CPU (cycles, µs at 48 MHz)

| Message | sfwa-dronecan fast path | sfwa-dronecan interpreter | dsdlc + libcanard | libuavcan |
| --- | --- | --- | --- | --- |
| NodeStatus | 1,291 (27 µs) | 7,025 (146 µs) | 3,216 (67 µs) | 7,397 (154 µs) |
| esc.RawCommand x8 | 7,154 (149 µs) | 12,447 (259 µs) | 11,431 (238 µs) | 25,328 (528 µs) |
| gnss.Fix2 | 22,198 (462 µs) | 38,068 (793 µs) | 37,388 (779 µs) | 107,451 (2239 µs) |
| LogMessage 90ch | 29,489 (614 µs) | 61,306 (1277 µs) | 76,064 (1585 µs) | 241,420 (5030 µs) |

### Receive latency: last frame in FIFO to decoded struct (cycles, µs at 48 MHz)

| Message | sfwa-dronecan fast path | sfwa-dronecan interpreter | dsdlc + libcanard | libuavcan |
| --- | --- | --- | --- | --- |
| NodeStatus | 1,231 (26 µs) | 6,966 (145 µs) | 3,157 (66 µs) | 6,300 (131 µs) |
| esc.RawCommand x8 | 3,317 (69 µs) | 8,611 (179 µs) | 6,520 (136 µs) | 13,744 (286 µs) |
| gnss.Fix2 | 4,355 (91 µs) | 20,226 (421 µs) | 18,992 (396 µs) | 57,283 (1193 µs) |
| LogMessage 90ch | 3,224 (67 µs) | 35,042 (730 µs) | 49,715 (1036 µs) | 166,115 (3461 µs) |

### Transmit: struct to frames in mailboxes, total CPU (cycles, µs at 48 MHz)

| Message | sfwa-dronecan fast path | sfwa-dronecan interpreter | dsdlc + libcanard | libuavcan |
| --- | --- | --- | --- | --- |
| NodeStatus | 1,584 (33 µs) | 7,649 (159 µs) | 3,542 (74 µs) | 6,183 (129 µs) |
| esc.RawCommand x8 | 6,479 (135 µs) | 11,954 (249 µs) | 10,978 (229 µs) | 16,378 (341 µs) |
| gnss.Fix2 | 19,962 (416 µs) | 35,961 (749 µs) | 36,260 (755 µs) | 56,007 (1167 µs) |
| LogMessage 90ch | 26,334 (549 µs) | 62,838 (1309 µs) | 60,687 (1264 µs) | 85,123 (1773 µs) |

### Breakdown (median cycles)

| Message | Library | Encode | Enqueue | Dequeue | Mailbox load | FIFO read | Transport receive | Decode |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| NodeStatus | sfwa-dronecan fast path | 129 | 995 | 413 | 47 | 83 | 1,099 | 109 |
| NodeStatus | sfwa-dronecan interpreter | 6,194 | 995 | 413 | 47 | 83 | 1,097 | 5,845 |
| NodeStatus | dsdlc + libcanard | 2,011 | 1,263 | 221 | 47 | 83 | 894 | 2,239 |
| NodeStatus | libuavcan | 2,034 | 3,902 | 200 | 47 | 83 | 5,358 | 1,956 |
| esc.RawCommand x8 | sfwa-dronecan fast path | 1,614 | 3,485 | 1,239 | 141 | 249 | 5,099 | 1,806 |
| esc.RawCommand x8 | sfwa-dronecan interpreter | 7,089 | 3,485 | 1,239 | 141 | 249 | 5,097 | 7,101 |
| esc.RawCommand x8 | dsdlc + libcanard | 4,495 | 5,679 | 663 | 141 | 249 | 5,710 | 5,472 |
| esc.RawCommand x8 | libuavcan | 4,216 | 11,421 | 600 | 141 | 249 | 18,456 | 6,623 |
| gnss.Fix2 | sfwa-dronecan fast path | 2,934 | 12,428 | 4,130 | 470 | 830 | 18,439 | 2,929 |
| gnss.Fix2 | sfwa-dronecan interpreter | 18,933 | 12,428 | 4,130 | 470 | 830 | 18,437 | 18,801 |
| gnss.Fix2 | dsdlc + libcanard | 15,336 | 18,244 | 2,210 | 470 | 830 | 18,417 | 18,141 |
| gnss.Fix2 | libuavcan | 16,027 | 37,510 | 2,000 | 470 | 830 | 67,571 | 39,050 |
| LogMessage 90ch | sfwa-dronecan fast path | 1,641 | 18,253 | 5,782 | 658 | 1,162 | 26,683 | 1,644 |
| LogMessage 90ch | sfwa-dronecan interpreter | 38,145 | 18,253 | 5,782 | 658 | 1,162 | 26,681 | 33,463 |
| LogMessage 90ch | dsdlc + libcanard | 30,127 | 26,808 | 3,094 | 658 | 1,162 | 26,184 | 48,718 |
| LogMessage 90ch | libuavcan | 28,945 | 52,720 | 2,800 | 658 | 1,162 | 101,102 | 139,156 |

## Flash

Each library's cost is its image minus a baseline image (mucan plus the harness, with a do-nothing adaptor), split by the link map: every section the linker kept is assigned to the transport (frames to transfers and back), the codecs (encoders, decoders, bit I/O, float16), sfwa-dronecan's interpreter (interpreter, schema blob, layout tables), or C runtime helpers the library pulled in (soft-float, division, `memcpy`), measured as the increase over the baseline. The adaptor is the bench's glue.

| Library | Transport | Codecs | Interpreter | C runtime added | **Library total** | Adaptor glue | Image | Image − baseline |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| sfwa-dronecan fast path | 3,498 | 2,674 | — | 152 | **6,324** | 904 | 21,762 | 7,266 |
| sfwa-dronecan interpreter | 3,498 | 424 | 3,294 | 176 | **7,392** | 876 | 22,800 | 8,304 |
| dsdlc + libcanard | 3,766 | 1,808 | — | 1,864 | **7,438** | 944 | 22,910 | 8,414 |
| libuavcan | 8,222 | 2,878 | — | 2,228 | **13,328** | 3,583 | 31,436 | 16,940 |

Baseline image: 14,496 bytes of the STM32F042's 32,768. Columns are bytes.

- C runtime: sfwa-dronecan adds only 64-bit shift and multiply helpers (Fix2 has 64-bit fields) and `memcpy`/`memset`; its float16 conversion is integer code. libcanard adds soft-float (its float16 conversion) and signed division; libuavcan adds soft-float and 64-bit division.
- libuavcan's adaptor includes the CAN driver and clock classes every libuavcan port must provide, and decode code the compiler inlined into the listeners, so its codec column is understated; library plus adaptor is the fairer comparison there. Its type-name strings are merged into another object's string section by the linker, which leaves the image difference about 130 bytes below the sum of the columns.
- In the interpreter build the "Codecs" column is the bit I/O and float16 conversion it shares with generated code.

## RAM

Static RAM is split into the library's own state (nodes or instances, arenas or pools, transfer ID variables, listeners, dispatchers, driver objects) and the application's message structs and payload buffers, which the harness keeps the same for every library. Pools were sized generously for the benchmark, so the table also gives the peak actually used, measured on the board, and the state the workload needs with each pool cut to that peak. Stack is the deepest point the library reached below the harness's run frame, found by painting the stack before each run; the baseline's 48 bytes are the harness itself, the register-level driver code and the SysTick interrupt.

| Library | Library state, as configured | Pool peak / configured | **Library state needed** | Library stack | Application message buffers |
| --- | --- | --- | --- | --- | --- |
| sfwa-dronecan fast path | 1,384 | 1,112 / 1,144 | **1,352** | 316 | 1,284 |
| sfwa-dronecan interpreter | 1,384 | 1,112 / 1,144 | **1,352** | 708 | 1,284 |
| dsdlc + libcanard | 988 | 672 / 896 | **764** | 344 | 1,280 |
| libuavcan | 2,295 | 504 / 1,120 | **1,679** | 872 | 1,180 |

Bytes. The STM32F042 has 6,144 bytes of RAM; mucan itself uses 1,181 (with the shrunk rings) and the harness 356.

- sfwa-dronecan reserves each subscription's reassembly buffer and every transmit-queue entry at initialisation (`dc_node_arena_size` gives the exact figure, so there is no pool to tune): here the four messages' maximum sizes plus 14 queued frames. libcanard and libuavcan share a block pool dynamically, which needs less memory for this workload but can run out under load.
- libuavcan's state includes its driver object with a 16-frame transmit ring: libuavcan hands frames straight to the driver, so a port needs one.
- The interpreter's deeper stack is its frame stack (one frame per nesting level of the message).

