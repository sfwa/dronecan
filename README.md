# sfwa-dronecan

[![sfwa/qa](https://sfwa-qa.e76.ch/v1/sfwa/dronecan/qa.svg)](https://github.com/sfwa/qa)
[![MC/DC](https://sfwa-qa.e76.ch/v1/sfwa/dronecan/mcdc.svg)](https://sfwa-qa.e76.ch/sfwa/dronecan)
[![Traceability](https://sfwa-qa.e76.ch/v1/sfwa/dronecan/trace.svg)](https://sfwa-qa.e76.ch/sfwa/dronecan)
[![RAM](https://sfwa-qa.e76.ch/v1/sfwa/dronecan/ram.svg)](https://sfwa-qa.e76.ch/sfwa/dronecan)
[![Stack](https://sfwa-qa.e76.ch/v1/sfwa/dronecan/stack.svg)](https://sfwa-qa.e76.ch/sfwa/dronecan)

SFWA DroneCAN (`sfwa-dronecan`) is a C11 core and a Python package implementing DroneCAN, including DSDL compilation, a full C profile, a lightweight bootloader profile, and compatibility layers for both `pydronecan` and `libcanard`. Both the generated C library and the Python package execute the same C11 codec and transport implementation. Compared with `pydronecan`, `sfwa-dronecan` offers greater robustness, specification compliance, and simpler installation. Compared with `libcanard`, `sfwa-dronecan` offers improved specification compliance, lower flash utilization for multi-type nodes, and higher encode/decode and transport throughput. MIT License.

Components:

- DSDL parser and C code generator
- Binary schema blob (DCSB v4) and table-driven codec interpreter
- Generated per-type fast-path codecs with zero-copy decode views
- Target code-size codec selector (`select`)
- `dronecan_dsdlc` API compatibility layer (including C++ wrappers)
- DroneCAN transport state machine (Chapter 4.1 classic CAN, Chapter 4.4 CAN FD, and redundant interfaces)
- Built-in node services (`NodeStatus`, `GetNodeInfo`, dynamic node ID allocation client, and centralized allocator)
- `libcanard` v0 compatibility shim
- Bootloader transport profile (`dc_tiny_*`, zero C standard library or soft-float dependencies)
- `pydronecan`-compatible Python `dronecan` package bound to the C11 core via `ctypes`

## Generating the C Library

```bash
PYTHONPATH=python python3 -m sfwa_dronecan generate -o out path/to/DSDL/uavcan path/to/DSDL/dronecan
```

This writes `out/dronecan.h`, `out/dronecan.c`, and (for native builds without `--canard-shim`) a single-node starter template `out/dronecan_node_template.c` with annotated tunable parameters, subscription wiring, arena sizing, and CAN driver hooks to copy into your application. `dronecan.h` and `dronecan.c` amalgamate the C11 core sources with C struct definitions, type macros (including each type's 16-bit `_CRC_SEED` and `DC_XFER_*` subscription descriptor), per-type encoders and decoders, and (in the full profile) the schema blob and interpreter. Without `-t`, all discovered DSDL types are generated for all directions.

Passing `-t` restricts generation to the specified types and directions. The generator computes transitive dependencies, propagates directions to nested structs, omits unreferenced types, and disables unused `DC_FEATURE_*` macros in `dronecan.h`.

```bash
PYTHONPATH=python python3 -m sfwa_dronecan generate -o out --frame classic \
    -t uavcan.protocol.NodeStatus=encode \
    -t uavcan.protocol.file.Read=request:encode,response:view \
    path/to/DSDL/uavcan
```

Directions are `encode`, `decode`, and `view` (zero-copy decoding where byte-array fields point into the input buffer). Directions can be joined with `+`, or abbreviated with `both` (`encode+decode`) and `all` (`encode+decode+view`).

Additional generator options:

- `--config file.json`: Reads generation settings from a JSON configuration file (schema in `python/sfwa_dronecan/config.py`).
- `--profile bootloader`: Excludes the schema blob and interpreter, includes the `dc_tiny_*` transport, and avoids C standard library and soft-float dependencies.
- `--no-reflective`: Omits the value-list API (`dc_encode_values`, `dc_decode_values`) and data type ID index (`dc_type_find`). Firmware that calls only generated per-type functions does not use these symbols; omitting them saves 476 B of flash for 20 interpreted types on Cortex-M0. Enabled by default under `--dsdlc`.

```c
#include "dronecan.h"

struct uavcan_protocol_NodeStatus msg = { .uptime_sec = 42 };
uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
int32_t len = dc_encode_uavcan_protocol_NodeStatus(&msg, buf, true /* TAO: classic CAN */);
```

### Generated Code vs. Interpreter

Each configured type can use generated C codec functions (default) or the table-driven interpreter (`--codec NAME=interpreter`). Both expose the same per-type C API. The `select` subcommand compiles both configurations with the target toolchain and picks the smaller binary:

```bash
PYTHONPATH=python python3 -m sfwa_dronecan select --cc arm-none-eabi-gcc \
    --cflags "-Os -mcpu=cortex-m0 -mthumb" -t ... -w resolved.json -o out path/to/DSDL/uavcan
```

`select` writes the resolved configuration (`-w`, accepted by `generate -c`), the generated library (`-o`), or both, and records the measured sizes in the generated file header. Linking the interpreter includes the schema blob and struct offset tables for all configured types while each per-type function reduces to an inline wrapper. Minimum flash size comes from choosing either generated codecs for all types or the interpreter for all types.

Cortex-M0 flash measurements (`tools/measure_size.py`, Arm GNU Toolchain 14.3, `-Os`, encoding and decoding all parts):

| Types | Generated code | Interpreter | Interpreter, `--no-reflective` | `dsdlc` + `libcanard` codec |
| --- | ---: | ---: | ---: | ---: |
| 6 node types | 2,302 B | 3,859 B | 3,627 B | 5,088 B |
| 20 peripheral types | 8,900 B | 6,537 B | 6,061 B | 12,654 B |
| All 126 standard types with IDs | 38,142 B | 17,513 B | 16,401 B | 54,272 B |

Interpreter runtime code is about 3 KB. Its tables occupy 16 B per type, 1 B per field plus 8 B per unique field descriptor in the schema blob (116 unique descriptors cover all 719 fields in the standard DSDL set), and 6 B per field in the struct offset table. Passing `--names` appends 64-bit type signatures and type/field name strings for host tools; embedded firmware uses the generated `_SIGNATURE` macros directly.

Host encode/decode throughput (`tools/measure_speed.py`, `cc -O2`, best of 7 runs of 1,000,000, TAO on; measured before the generated codecs were last reworked):

| Message | Wire bytes | Interpreter | Fast path | Fast path, view decode | `dsdlc` + `libcanard` |
| --- | ---: | ---: | ---: | ---: | ---: |
| `NodeStatus` | 7 | 39 / 40 ns | 1 / 1 ns | 1 / 1 ns | 12 / 20 ns |
| `esc.RawCommand` (8 items) | 14 | 50 / 52 ns | 8 / 8 ns | 8 / 8 ns | 35 / 44 ns |
| `gnss.Fix2` | 62 | 181 / 198 ns | 10 / 23 ns | 9 / 23 ns | 117 / 137 ns |
| `LogMessage` (90 chars) | 91 | 26 / 27 ns | 4 / 4 ns | 4 / 3 ns | 194 / 290 ns |

Cortex-M4 encode/decode executed instructions (`tools/measure_speed.py --target cortex-m4`, `arm-none-eabi-gcc -Os -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard`, QEMU `mps2-an386 -icount shift=0`, 4,000 iterations, TAO on; instruction counts exclude flash wait states and pipeline stalls):

| Message | Wire bytes | Interpreter | Fast path | Fast path, view decode | `dsdlc` + `libcanard` |
| --- | ---: | ---: | ---: | ---: | ---: |
| `NodeStatus` | 7 | 1,330 / 1,213 insns | 33 / 25 insns | 33 / 25 insns | 522 / 829 insns |
| `esc.RawCommand` (8 items) | 14 | 1,774 / 1,644 insns | 493 / 474 insns | 493 / 474 insns | 1,403 / 1,752 insns |
| `gnss.Fix2` | 62 | 5,157 / 4,757 insns | 745 / 653 insns | 745 / 653 insns | 4,526 / 4,614 insns |
| `LogMessage` (90 chars) | 91 | 1,401 / 1,476 insns | 428 / 432 insns | 428 / 421 insns | 7,541 / 10,315 insns |

Estimated Cortex-M4F cycles per message (`tools/measure_cycles.py`, classic CAN, `-Os`, Arm GNU Toolchain 14.3). [`sfwa/mcu-bench`](https://github.com/sfwa/mcu-bench) models each instruction's cycles, pipeline stalls and branches, but not flash wait states. TX is encode, publish and draining the transmit queue; RX is every frame through the transport, then decode:

| Message | Interpreter encode / decode | Generated encode / decode | `dc_node_*` TX / RX | `libcanard` shim TX / RX |
| --- | ---: | ---: | ---: | ---: |
| `NodeStatus` | 1,906 / 1,766 | 42 / 34 | 1,000 / 413 | 1,521 / 878 |
| `esc.RawCommand` (8 items) | 2,518 / 2,374 | 658 / 659 | 2,420 / 1,917 | 3,047 / 2,910 |
| `gnss.Fix2` | 7,650 / 7,016 | 1,127 / 916 | 5,827 / 5,053 | 6,793 / 7,253 |
| `LogMessage` (90 chars) | 1,995 / 2,100 | 628 / 638 | 7,032 / 6,596 | 8,194 / 9,418 |

`LogMessage` depends on the C library: that toolchain's `newlib-nano` copies a byte at a time.

On Cortex-M3 and up, generated code and the core read and write byte-aligned 16- and 32-bit fields as whole words at any address. Firmware that sets `CCR.UNALIGN_TRP` must be compiled with `-mno-unaligned-access`, which selects byte accesses (as does `-DDC_UNALIGNED_LE=0`).

In the dual classic/CAN FD build of the instruction counts, `LogMessage.text` is unaligned when TAO is off (preceded by a 7-bit length prefix), so the view decoder copies it. Under `--frame classic`, byte-aligned tail arrays slice directly into the input buffer.

### `dronecan_dsdlc` Compatibility Mode

Passing `--dsdlc` emits the `dronecan_dsdlc` API alongside the core library: per-type headers, `dronecan_msgs.h`, `X_encode(msg, buffer [, tao])`, `X_decode(const CanardRxTransfer*, msg)`, the `_ID`, `_SIGNATURE`, and `_MAX_SIZE` macros, and the `libcanard` C++ wrappers (`cxx_iface`, guarded by `DRONECAN_CXX_WRAPPERS`) for `Canard::Publisher`, `Subscriber`, `Server`, and `Client`. Compile with `libcanard`'s `canard.h` on the include path, or pass `--canard-shim`. Without `--canard-shim`, `X_decode()` gathers scattered `libcanard` transfers into a bounded stack buffer of at most `DC_CANARD_DECODE_STACK` bytes (1,024 by default), and `X_decode_scratch()` accepts a caller-supplied buffer; transfers larger than the buffer are rejected rather than truncated.

Intentional differences from `dronecan_dsdlc` (see `conformance/REPORT.md` and `conformance/SPECIFICATION.md`):

- Encoding a dynamic array whose length exceeds its DSDL maximum, or a union with an out-of-range tag, returns `0` instead of truncating.
- Out-of-range saturated scalars clamp to range instead of wrapping.
- Tail array optimization (TAO) applies to the final element of an array of structures.
- Classic CAN trailing bytes and incomplete trailing TAO elements are accepted on decode.
- An empty payload for a TAO array of structures decodes with length 0.

For in-range values of all standard types, serialized output matches `dronecan_dsdlc` byte-for-byte.

### Transport Layer, Node Services, and Bootloader Profile

The full profile includes the `dc_node_*` transport state machine with per-interface transmit queues. The caller supplies received CAN frames, monotonic microsecond timestamps, and all memory via one caller-allocated 8-byte-aligned arena sized at compile time from the subscription list with `DC_ARENA_SIZE()` / `DC_SERVICES_ARENA_SIZE()` (or the lower-level `DC_NODE_ARENA_SIZE()` / `DC_NODE_ARENA_SIZE_DYNAMIC()` primitives, matching `dc_node_arena_size()` byte-for-byte). The transport performs no hardware I/O, clock reads, or heap allocation.

Passing `--services node[,allocation]` adds periodic `NodeStatus` publication, a `GetNodeInfo` server, and the dynamic node ID allocation client (`dc_services_*`). Enabling `DC_FEATURE_ALLOCATOR` adds the centralized dynamic node ID allocator server (`dc_allocator_*`). Outbound transfer IDs are tracked in `tid_slots` and reclaimed after the 2-second transfer ID timeout (Chapter 4.1). When all slots are active, `dc_publish` and `dc_request` return `DC_ERR_FULL`.

```c
/* List each application subscription once: (DC_XFER_<TYPE>, senders, handler, user_ctx).
 * Use DC_XFER_<TYPE>_AT(dtid) for custom or remapped vendor DTIDs. */
#define APP_SUBS(X) \
    X(DC_XFER_UAVCAN_EQUIPMENT_ESC_RAWCOMMAND, 1U, on_raw_command, NULL)

static dc_services_t svc;                       /* populate svc.info: name, versions, unique ID */
static const dc_subscription_t subs[] = {
    DC_SERVICES_SUBSCRIPTIONS(&svc),
    APP_SUBS(DC_SUB_ENTRY)
};
/* User-tunable capacities: tx_capacity (frames), tid_slots (outbound streams), pending_requests. */
static _Alignas(8) uint8_t arena[DC_SERVICES_ARENA_SIZE(APP_SUBS, 16U, 4U, 0U)];
dc_node_config_t cfg = {
    .subscriptions = subs, .subscription_count = (uint16_t)(sizeof subs / sizeof subs[0]),
    .tx_capacity = 16U, .tid_slots = 4U,
};
dc_node_init(&node, &cfg, arena, sizeof arena); /* sizeof arena == dc_node_arena_size(&cfg) */
dc_services_init(&svc, &node, now_us);
/* Per received frame: dc_rx_frame(&node, &frame, now_us);
 * Periodic (~10 ms):  dc_node_tick(&node, now_us); dc_services_tick(&svc, now_us);
 * Per CAN interface:  while ((f = dc_tx_peek(&node, iface, now_us))) { send(f); dc_tx_pop(&node, iface); } */
```

Subscription and arena sizing helpers match `dc_node_arena_size()` byte-for-byte across classic CAN and CAN FD builds:

- `DC_XFER_<TYPE>` (and `DC_XFER_<TYPE>_AT(dtid)`) are generated in `dronecan.h` for every DSDL type/part and expand to its transfer kind, DTID, CRC-16 seed, and max payload size. Use `DC_SUB(DC_XFER_<TYPE>, senders, handler, user)` for standalone `dc_subscription_t` initializers or `APP_SUBS(DC_SUB_ENTRY)` for single-source-of-truth tables.
- `DC_ARENA_SIZE(sub_list, tx_capacity, tid_slots, pending_requests)` and `DC_SERVICES_ARENA_SIZE(sub_list, tx_capacity, tid_slots, pending_requests)` (plus `*_DYNAMIC` variants when `config.accept != NULL`) derive the subscription count, total sender sessions, and RX reassembly buffers automatically from `sub_list` (pass `DC_NO_SUBS` when there are no application subscriptions).
- The lower-level `DC_SUB_BUFFER_SIZE(max_payload, senders)`, `DC_NODE_ARENA_SIZE(...)`, `DC_NODE_ARENA_SIZE_DYNAMIC(...)`, and `DC_SERVICES_SUBSCRIPTION_COUNT` / `DC_SERVICES_SENDER_COUNT` / `DC_SERVICES_RX_BUFFERS` primitives remain available when sizing directly from counts.
- Running `sfwa_dronecan generate` also writes `dronecan_node_template.c` — a compiling single-node starter file pre-populated with your configured types, annotated tunable parameters, and CAN driver hooks.
- Arena RAM scales directly with `tx_capacity` (32 B/frame in classic builds, 88 B/frame in CAN FD builds), `senders` (`sizeof(dc_session_t)` plus `max_payload + DC_RX_FD_PAD` each); classic-only builds (`--frame classic`) omit the 64-byte CAN FD frame storage and 63-byte per-sender RX pad, reducing a typical node arena from ~3–4 KB to ~0.8–1.5 KB.

Transport and services flash cost (`tools/measure_node.py`, Arm GNU Toolchain 14.3, `-Os`):

| CPU | Frames | `sfwa-dronecan` transport | `libcanard` | Transport + services + codecs |
| --- | --- | ---: | ---: | ---: |
| Cortex-M0 | classic | 4,120 B | 4,772 B | 5,052 B |
| Cortex-M0 | classic + CAN FD | 4,416 B | 4,996 B | 5,532 B |
| Cortex-M4 | classic | 4,096 B | 3,916 B | 4,856 B |
| Cortex-M4 | classic + CAN FD | 4,380 B | 4,140 B | 5,348 B |

Bootloader profile flash cost (`tools/measure_bootloader.py`, 6 firmware-update types, `-Os`, zero `libc` or soft-float routines linked; classic builds reject CAN FD frames, and CAN FD builds reject wholly classic transfers):

| CPU | Frames | Total | Transport | Codecs and helpers |
| --- | --- | ---: | ---: | ---: |
| Cortex-M0 | classic | 2,168 B | 994 B | 752 B |
| Cortex-M0 | CAN FD | 2,628 B | 1,174 B | 1,014 B |
| Cortex-M4 | classic | 2,094 B | 928 B | 762 B |
| Cortex-M4 | CAN FD | 2,562 B | 1,082 B | 1,060 B |

### `libcanard` Compatibility Shim and ArduPilot `AP_Periph`

Passing `--dsdlc --canard-shim` provides the `libcanard` v0 C API (`canard.h`: `canardInit`, `canardBroadcastObj`, `canardHandleRxFrame`, `canardPeekTxQueue`, and related functions) on top of `dc_node_*`. Applications and C++ wrappers written for `libcanard` compile without linking `libcanard`.

As in `libcanard`, the arena passed to `canardInit` is partitioned into one fixed-block pool shared by transmit frames, receive sessions, and reassembly chains, plus one contiguous delivery buffer of `DC_CANARD_BUFFER_SIZE` bytes. The shim accepts any transfer permitted by `should_accept`, supports concurrent senders, and reclaims idle sessions in `canardCleanupStaleTransfers`. Delivered payloads are contiguous, and reception enforces Chapter 4.1 deduplication (dropping duplicate single-frame transfers that `libcanard` delivers twice). The block pool compiles only when `DC_FEATURE_DYNAMIC` is enabled; native `dc_node_*` builds use statically sized subscription buffers.

In ArduPilot's `AP_Periph` (`MatekL431-Periph` for classic CAN; `CubeOrange-periph` for CAN FD), the shim and generated codecs replace `libcanard` and `dronecan_dsdlc` without modifying application code. The figures in the rest of this section predate the last rework of the codecs and transport, which made both smaller and faster:

| Board | Stock flash / static RAM | `sfwa-dronecan` flash / static RAM | DroneCAN code, stock → sfwa |
| --- | ---: | ---: | ---: |
| `MatekL431-Periph` | 207,816 / 30,668 B | 208,892 / 30,872 B | 10,042 → 10,964 B |
| `CubeOrange-periph` | 304,372 / 125,120 B | 307,160 / 125,388 B | 9,974 → 12,649 B |

On CAN FD targets, types whose final field is a TAO-eligible dynamic array emit both TAO and non-TAO codec paths. Those dual paths account for most of the code-size difference on `CubeOrange-periph`.

The trade-off for those 0.9–2.7 KB of DroneCAN flash is lower CPU usage, lower receive latency, and specification-conformant wire handling (saturated cast clamping, TAO on struct arrays, single-frame deduplication, and zero-length TAO decoding). End-to-end TX (`X_encode` + `canardBroadcastObj` + queue drain) and RX (`canardHandleRxFrame` + `X_decode`) timings measured with the `AP_Periph` compile-time configurations (`tools/measure_shim.py`, host `cc -O2`, best of 7 runs of 200,000):

| Config / Message | Bytes / frames | `dsdlc` + `libcanard` (TX / RX) | `sfwa-dronecan` shim (TX / RX) | Speedup (TX / RX) |
| --- | --- | ---: | ---: | ---: |
| `MatekL431-Periph` (classic): `NodeStatus` | 7 B / 1 | 21 / 24 ns | 15 / 16 ns | 1.4x / 1.6x |
| `MatekL431-Periph` (classic): `esc.RawCommand` (8 items) | 14 B / 3 | 168 / 186 ns | 79 / 81 ns | 2.1x / 2.3x |
| `MatekL431-Periph` (classic): `gnss.Fix2` | 62 B / 10 | 582 / 643 ns | 316 / 317 ns | 1.8x / 2.0x |
| `MatekL431-Periph` (classic): `LogMessage` (90 chars) | 91 B / 14 | 868 / 1,082 ns | 454 / 431 ns | 1.9x / 2.5x |
| `CubeOrange-periph` (CAN FD): `NodeStatus` | 7 B / 1 | 22 / 25 ns | 19 / 15 ns | 1.1x / 1.6x |
| `CubeOrange-periph` (CAN FD): `esc.RawCommand` (8 items) | 15 B / 1 | 50 / 56 ns | 27 / 22 ns | 1.9x / 2.6x |
| `CubeOrange-periph` (CAN FD): `gnss.Fix2` | 63 B / 1 | 130 / 144 ns | 30 / 39 ns | 4.3x / 3.7x |
| `CubeOrange-periph` (CAN FD): `LogMessage` (90 chars) | 92 B / 2 | 881 / 952 ns | 404 / 393 ns | 2.2x / 2.4x |

On hardware, STM32F042 (Cortex-M0 at 48 MHz, bxCAN loopback, `TIM2` cycle counter; full results in `benchmarks/stm32f042-mucan.md`) shows the same 1.4x–3.2x reduction in total TX/RX cycles and up to 10.1x lower final-frame receive latency through the `libcanard` shim:

| Message (classic CAN, 48 MHz Cortex-M0) | `dsdlc` + `libcanard` (TX / RX) | `sfwa-dronecan` shim (TX / RX) | Final-frame RX latency |
| --- | ---: | ---: | ---: |
| `NodeStatus` (7 B, 1 frame) | 3,542 / 3,216 cyc (74 / 67 µs) | 2,512 / 1,741 cyc (52 / 36 µs) | 66 → 34 µs (1.9x) |
| `esc.RawCommand` (8 items, 14 B, 3 frames) | 10,978 / 11,431 cyc (229 / 238 µs) | 6,196 / 6,220 cyc (129 / 130 µs) | 136 → 66 µs (2.1x) |
| `gnss.Fix2` (62 B, 10 frames) | 36,260 / 37,388 cyc (755 / 779 µs) | 16,247 / 17,773 cyc (338 / 370 µs) | 396 → 104 µs (3.8x) |
| `LogMessage` (90 chars, 91 B, 14 frames) | 60,687 / 76,064 cyc (1,264 / 1,585 µs) | 20,306 / 23,419 cyc (423 / 488 µs) | 1,036 → 103 µs (10.1x) |

Native `dc_node_*` fast-path calls avoid the shim wrapper and are faster still on the same STM32F042 hardware (4.4x total RX and 18.5x final-frame RX latency on `LogMessage`).

### Embedded Build System Integration

In addition to single-file amalgamation via `sfwa_dronecan generate`, the standalone C11 core (`c/core/`) ships build metadata for common embedded ecosystems:

- **CMake:** `add_subdirectory(dronecan)` provides `sfwa::dronecan_core` (full profile) and `sfwa::dronecan_bootloader` (bootloader profile).
- **ESP-IDF:** Root `idf_component.yml`, `Kconfig` (`menu "SFWA DroneCAN"`), and an `ESP_PLATFORM` branch in `CMakeLists.txt` expose profile, frame format, interpreter, and `libcanard` shim options via `menuconfig`.
- **PlatformIO:** Root `library.json` configures `c/core/` with `-std=c11` across all platforms and frameworks (`DC_FEATURE_*` and `CANARD_*` macros can be overridden via `build_flags`).
- **Zephyr:** `zephyr/module.yml`, `zephyr/Kconfig` (`CONFIG_SFWA_DRONECAN`), and `zephyr/CMakeLists.txt` register the module for `west` and `ZEPHYR_EXTRA_MODULES`.

### Additional CLI Tools

`python3 -m sfwa_dronecan compat --old OLD_DIRS --new NEW_DIRS` compares two DSDL trees and reports changes in data type signatures, default data type IDs, and maximum serialized sizes.

## Python Package

```bash
python3 conformance/run.py     # initial setup: fetches standard DSDL (or set SFWA_DRONECAN_DSDL)
pip install .                  # compiles C11 core into the wheel; extras: [serial], [python-can], [mavlink]
```

Building without the standard DSDL tree fails at build time instead of producing an unimportable wheel. A source distribution (`python3 setup.py sdist`) bundles both the C11 core and the standard DSDL definitions for offline wheel builds.

The package installs under the `dronecan` module name with a `pydronecan`-compatible API:

```python
import dronecan
node = dronecan.make_node('mcast:0', node_id=100)          # or slcan:/dev/ttyACM0, can0, mavcan:..., vbus:name
node.add_handler(dronecan.uavcan.protocol.NodeStatus, lambda e: print(e.transfer.source_node_id, e.message))
node.request(dronecan.uavcan.protocol.GetNodeInfo.Request(), 42, lambda e: print(dronecan.to_yaml(e)))
node.spin()
```

Serialization, deserialization, and scalar casting execute in the C11 interpreter via `ctypes` (using the value-list API), and frame segmentation and reassembly execute in the C11 transport. DSDL files are parsed by the `sfwa_dronecan` frontend without `eval` or arbitrary code execution; vendor definitions load at runtime via `dronecan.load_dsdl(path)`.

Prebuilt wheels ship a compiled shared library compatible across Python versions. From a source checkout, the library compiles on first import with the host C compiler and caches per user.

Differences and additions relative to `pydronecan`:

**Wire format and types**

- Scalar casting follows the C11 specification implementation (`pydronecan` saturates `int64` to 2^63).
- Received transfers enforce Chapter 4.1 deduplication (dropping duplicate single-frame transfers) and accept mixed classic CAN / CAN FD transfers.
- Message instances implement value equality and are unhashable (`pydronecan` hashes mutable messages by object identity).
- The standard `mppt` namespace loads by default. `load_dsdl(..., exclude_dist=True)` merges into existing namespaces instead of replacing them.
- Static arrays fail to encode if their length differs from the fixed DSDL size (for example after `del` or `clear()`). Assigning a shorter sequence to a static array field zero-pads it on assignment.
- Assigning a compound value to a field or inserting one into an array performs a deep copy (`pydronecan` shallow-copies); DSDL type metadata objects are not copied.
- `msg._payload(tao, strict=True)` raises on out-of-range values instead of saturating or truncating.
- An anonymous `Transfer` keeps its chosen discriminator across emitted frames.

**Node and services**

- `Node` accepts an injectable `clock=` source for deterministic simulation, exposes `transport_stats()`, and accepts receive payloads up to 65,472 bytes (leaving room for CAN FD DLC padding so vendor types loaded after node creation can be received).
- Automatic service responders reply using the frame format (CAN FD or classic CAN) of the incoming request.
- The dynamic node ID allocator records conflicting nodes observed on previously allocated IDs (such as statically configured nodes) so the displaced node receives an unused ID on its next request. `dynamic_node_id_range` validates ordering and bounds `1..125`, raising `ValueError` otherwise.
- `periodic()` rejects non-positive intervals. Log severity levels `4..7` log as errors instead of raising.
- `dronecan.app` adds `param_client` and `firmware_update` alongside `pydronecan`'s node monitor, allocator, file server, and collectors. `sfwa_dronecan.aio` provides an `asyncio` node adapter.

**Drivers and virtual bus**

- The SLCAN driver uses POSIX `termios` directly on Linux and macOS without requiring `pyserial`, and rejects frames whose payload length disagrees with their DLC.
- `vbus:` and `sfwa_dronecan.vbus` provide an in-process virtual CAN bus with a simulated clock, seeded frame loss, duplication, reordering, and error injection, plus `CNodeLibrary` for attaching compiled C nodes as shared libraries.
- The multicast driver (`mcast:`) respects `SITL_MULTICAST_IF_ADDR`, matching ArduPilot SITL, and drops frames exceeding the format limit.
- Multicast and MAVLink drivers drop and count incoming frames with a warning on receive-queue overflow while keeping the I/O worker running (`pydronecan`'s worker exits), retry a failed transmission after reconnecting, and raise `DriverError` from `receive()` after the I/O process exits.
- The log reader rejects log headers with unknown flags.

## Verification Status

- **On-device C11 core (`sfwa/qa` v0.3.0):** 91 requirements in `spec/reqs/*.toml` with 100% traceability coverage (`trace`, 0 violations); 100.00% region, function, line, branch, and MC/DC coverage across all 12 `c/core/*` files in both `default` (365/365 MC/DC conditions) and `classic-wide` (353/353 MC/DC conditions) build configurations (`docs/coverage_baseline.md`); strict MISRA-C:2012 static analysis with 0 undeviated findings and 9 audited deviations (`docs/misra_deviations.toml`); 0 coupling violations and 0 mutable globals (`coupling`); 0 DO-332 violations (`do332`); 0 forbidden symbols (`embedded`); bounded Cortex-M7 stack and call-graph (`resources`); and QEMU Cortex-M7 target tests pass (`target-test`).
- **Generated C codecs (`tools/check_generated_mcdc.py`):** 100.00% region (2,294/2,294), function (228/228), line (2,872/2,872), branch (1,438/1,438), and MC/DC (4/4) coverage across 31 synthetic DSDL types (`tests/dsdl/qa/`) compiled across five generator configurations (`dual`, `classic`, `fd`, `dsdlc_gather`, `dsdlc_shim`; `docs/generated_coverage_baseline.md`).
- **Conformance suite (`conformance/REPORT.md`):** All serialization and transport vectors pass across all five `sfwa-dronecan` columns (`pydronecan` fails 7 serialization cases and 2 transport cases; `libcanard` + `dronecan_dsdlc` fails 20 serialization cases and 1 transport case).
- **`pydronecan` test suite:** All tests pass except one test asserting `pydronecan`'s `int64` saturation bug.
- **`dronecan_dsdlc` interoperability:** Generating ArduPilot's 382 DSDL files with `sfwa-dronecan` in place of `pydronecan` produces byte-identical output.
- **ArduPilot SITL (`copter` and `AP_Periph` built against `sfwa-dronecan`):** `CANGPSCopterMission`, `TestLogDownloadMAVProxyCAN`, `BattCANReplaceRuntime`, and `BattCANSplitAuxInfo` pass. `DroneCANCompass` fails identically on macOS with upstream `pydronecan`.
- **DroneCAN GUI Tool:** Operates unmodified over multicast, enumerating nodes, querying `GetNodeInfo`, and decoding multi-frame transfers in the bus monitor.

## Repository Layout

| Path | Contents |
| --- | --- |
| `c/core/` | C11 core: public headers, bit I/O, IEEE 754 binary16 codec, schema access, interpreter, transport state machine, node services, `libcanard` shim, and bootloader transport |
| `python/sfwa_dronecan/` | DSDL frontend, schema blob and C amalgamation emitters, value-list conversion, CLI, `runtime/` (`ctypes` bindings), `vbus.py`, and `aio.py` |
| `python/dronecan/` | `pydronecan`-compatible package: `dsdl`, `transport`, `node`, `driver`, `app`, and `introspect` |
| `spec/reqs/` | Requirements TOML suite (`core`, `codec`, `transport`, `services`, `canard_shim`, `bootloader`) for on-device C11 code |
| `docs/` | `sfwa/qa` verification artifacts: core and generated-codec coverage baselines, deactivated-code justification, MISRA baseline/deviations, and safety manual |
| `tests/` | Python unit/integration/compatibility/robustness suites, synthetic DSDL QA fixtures (`tests/dsdl/qa/`), and `tests/c/` C11 unit + target test suite (`CMakeLists.txt`, `.sfwa-qa.toml`) |
| `tools/check_generated_mcdc.py` | Verifies 100.00% Clang region, function, line, branch, and MC/DC coverage on verbatim generated codecs across five generator configurations |
| `tools/measure_size.py` | Cortex-M0/M4 flash comparison: interpreter, generated fast path, and `dronecan_dsdlc` + `libcanard` |
| `tools/measure_speed.py` | Host (`ns`) and Cortex-M4/M7 (`insns` via QEMU `-icount`) encode/decode throughput comparison across interpreter, fast path, views, and `dronecan_dsdlc` + `libcanard` |
| `tools/measure_cycles.py` | Estimated Cortex-M4F/M7 cycles (`sfwa/mcu-bench`) for the codecs, transport, and `libcanard` shim, with before/after comparison |
| `tools/measure_shim.py` | Host end-to-end TX/RX `libcanard` API throughput comparison for `AP_Periph` classic CAN and CAN FD configs |
| `tools/measure_node.py` | Cortex-M0/M4 flash comparison: transport (`dc_node_*` vs. `libcanard`) and node services |
| `tools/measure_bootloader.py` | Cortex-M0/M4 flash measurement of the bootloader profile; fails if `libc` or soft-float symbols are linked |
| `benchmarks/` | On-hardware STM32F042 (Cortex-M0) cycle, flash, and RAM benchmarks comparing `sfwa-dronecan`, `libcanard`, and `libuavcan` |
| `idf_component.yml`, `Kconfig`, `library.json`, `zephyr/` | Standalone C11 core library metadata for ESP-IDF, PlatformIO, and Zephyr |
| `conformance/` | Specification conformance vector suite, consolidated DroneCAN specification (`SPECIFICATION.md`), and cross-library report (`REPORT.md`) |

## Testing

```bash
python3 conformance/run.py
python3 -m unittest discover -s tests
```

Run `conformance/run.py` first to fetch the pinned DSDL repository and upstream reference libraries required by the full test suite. The size-selection test requires `arm-none-eabi-gcc` and is skipped if that toolchain is absent.

On-device C11 QA gates (`sfwa/qa` v0.3.0):

```bash
sfwa-qa trace
sfwa-qa coverage --no-html
sfwa-qa coupling
sfwa-qa do332
sfwa-qa embedded
sfwa-qa resources
sfwa-qa target-test
python3 tools/check_generated_mcdc.py
```

Python test modules (`tests/`):

| Module | Covers |
| --- | --- |
| `test_compiler` | DSDL frontend, configuration, feature switches, service parts, C names, and `compat` |
| `test_roundtrip`, `test_schema_format` | Random round trips through the C value-list tier; schema format 4 |
| `test_fastpath` | Fast-path configuration, pruning, partial TAO items, and differential check against the interpreter |
| `test_generated_mcdc` | 100.00% Clang region, function, line, branch, and MC/DC verification of verbatim generated codecs |
| `test_selection` | Target code-size codec selection |
| `test_robustness` | Random payloads and schema blobs under sanitizers |
| `test_node` | Full-profile transport: vectors, scenarios, sessions, build limits, and node services |
| `test_allocation` | Dynamic node ID allocation: C client/server and Python server |
| `test_transport` | Bootloader transport profile: vectors and frame-format validation |
| `test_dsdlc_compat` | `dronecan_dsdlc` compatibility: `libcanard` examples, C++ loopback, byte compatibility, and shim |
| `test_runtime` | `ctypes` runtime: transport, codec, and native library build |
| `test_python`, `test_python_node`, `test_python_dsdl` | `pydronecan` compatibility suite, conformance vectors, virtual bus, node, and DSDL parser |
| `test_apps` | `dronecan.app` utilities and serial tunnel |
| `test_drivers_*` | SLCAN/POSIX serial, UDP multicast, MAVCAN, SocketCAN, `python-can`, log playback, `vbus:`, and shared hooks |
