# sfwa-dronecan

One C11 core and one Python package implementing DroneCAN, with the wire format written
down once and tested against the specification. MIT licence.

Status: DSDL compiler, schema blob, interpreter, generated fast path with views, size-based codec
selection, dronecan_dsdlc compatibility mode, the transport (chapter 4.1, CAN FD, redundant
interfaces), built-in node services, a libcanard compatibility shim, and a bootloader transport
profile. The Python binding follows.

## Generating the library

```bash
PYTHONPATH=python python3 -m sfwa_dronecan generate -o out path/to/DSDL/uavcan path/to/DSDL/dronecan
```

This writes `out/dronecan.h` and `out/dronecan.c`: the core, copied verbatim, plus structs,
macros (including each type's 16-bit `_CRC_SEED`), generated encoders and decoders, and in the
full profile the schema blob and interpreter. With no `-t` options every type is included in
every direction.

Name the types an application uses and the directions it needs, and everything else follows:
nested types inherit those directions, unused types are left out, and the generated header
switches off core features no remaining type needs.

```bash
PYTHONPATH=python python3 -m sfwa_dronecan generate -o out --frame classic \
    -t uavcan.protocol.NodeStatus=encode \
    -t uavcan.protocol.file.Read=request:encode,response:view \
    path/to/DSDL/uavcan
```

Directions are `encode`, `decode` and `view` (decode with byte arrays pointing into the payload
instead of copied), joined with `+`, or `both`/`all`. `--config file.json` takes the same
settings as JSON (see `python/sfwa_dronecan/config.py`). `--profile bootloader` drops the
interpreter and schema, adds the minimal transport (`dc_tiny_*`), and uses no C library.

```c
#include "dronecan.h"

struct uavcan_protocol_NodeStatus msg = { .uptime_sec = 42 };
uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
int32_t len = dc_encode_uavcan_protocol_NodeStatus(&msg, buf, true /* TAO: classic CAN */);
```

### Generated code or the interpreter

Each configured type is implemented by generated code (the default) or by the table-driven
interpreter (`--codec NAME=interpreter`); the API is the same either way. `select` builds both
for your target and keeps the smaller:

```bash
PYTHONPATH=python python3 -m sfwa_dronecan select --cc arm-none-eabi-gcc \
    --cflags "-Os -mcpu=cortex-m0 -mthumb" -t ... -w resolved.json -o out path/to/DSDL/uavcan
```

It writes the resolved configuration (`-w`, for `generate -c`) and/or the library (`-o`), and the
generated banner records the measurement. Once the interpreter is linked, its schema and offset
tables cover every configured type and each function is an inline call, so the answer is all or
nothing. On Cortex-M0:

| Types | Generated code | Interpreter |
| --- | --- | --- |
| 6 node types | 2,592 B | 4,354 B |
| 20 peripheral types | 12,676 B | 8,050 B |
| All 126 standard types with IDs | 55,366 B | 26,082 B |

The interpreter's tables cost 16 B per type and 14 B per field (8 in the blob, 6 in the offset
table); its code is about 3 KB. `--names` adds type signatures and type and field names to the
blob for tools; firmware has the signatures as `_SIGNATURE` macros.

### Drop-in replacement for dronecan_dsdlc

`--dsdlc` adds dsdlc's API on top: per-type headers and `dronecan_msgs.h`, `X_encode(msg, buffer
[, tao])` and `X_decode(const CanardRxTransfer*, msg)`, the `_ID`, `_SIGNATURE` and `_MAX_SIZE`
macros, and the libcanard C++ wrappers (`cxx_iface`, behind `DRONECAN_CXX_WRAPPERS`) used by
`Canard::Publisher`, `Subscriber`, `Server` and `Client`. Compile with libcanard's `canard.h` on the
include path. Differences from dsdlc:

- An array longer than its maximum, or a union with an invalid tag, makes `X_encode` return 0
  instead of silently truncating.
- Where dsdlc departs from the spec (see `conformance/REPORT.md`), this follows the spec and the
  receive policy: out-of-range saturated values clamp instead of wrapping, the last structure in
  a TAO array uses TAO, trailing bytes on classic CAN and a partial last TAO item are accepted,
  and an empty payload that is only a TAO array of structures decodes. For in-range values of
  every standard type the bytes are identical to dsdlc's.

### Transport and node services

The full profile includes the transport (`dc_node_*`): a state machine that takes received frames
with timestamps and fills a transmit queue the application drains per interface. It does no I/O,
reads no clock and never allocates; everything lives in one arena sized from the subscriptions.
`--services node[,allocation]` adds NodeStatus publishing, a GetNodeInfo server and the dynamic node
ID allocation client.

```c
static dc_services_t svc;                       /* fill svc.info: name, versions, unique ID */
static const dc_subscription_t subs[] = {
    DC_SERVICES_SUBSCRIPTIONS(&svc),
    {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_ID, UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_CRC_SEED,
     UAVCAN_EQUIPMENT_ESC_RAWCOMMAND_MAX_SIZE, 1, on_raw_command, NULL},
};
dc_node_config_t cfg = {.subscriptions = subs, .subscription_count = 3, .tx_capacity = 32, .tid_slots = 8};
dc_node_init(&node, &cfg, arena, sizeof arena);     /* dc_node_arena_size(&cfg) says how big */
dc_services_init(&svc, &node, now_us);
/* per received frame: dc_rx_frame(&node, &frame, now_us);
 * every ~10 ms: dc_node_tick(&node, now_us); dc_services_tick(&svc, now_us);
 * per interface: while ((f = dc_tx_peek(&node, iface, now_us))) { send f; dc_tx_pop(&node, iface); } */
```

`--dsdlc --canard-shim` also provides libcanard's API (`canard.h`: `canardInit`, `canardBroadcastObj`,
`canardHandleRxFrame`, `canardPeekTxQueue` and the rest) on this transport, so code written for
libcanard, including its C++ wrappers, builds without libcanard. As in libcanard, `canardInit`'s
arena becomes one pool of blocks shared by the transmit queue, receive sessions and reassembly
(plus one delivery buffer of `DC_CANARD_BUFFER_SIZE` bytes), so the shim accepts whatever
`should_accept` admits, many senders at once, and frees idle sessions on `canardCleanupStaleTransfers`.
Received payloads are contiguous, and reception follows chapter 4.1 (a repeated single-frame
transfer is dropped, where libcanard delivers it twice). The block pool is compiled only with the
shim (`DC_FEATURE_DYNAMIC`); native builds keep their fixed, pre-sized subscriptions.

In ArduPilot's AP_Periph (MatekL431-Periph, classic CAN; CubeOrange-periph, CAN FD) the shim and
generated code replace libcanard and dronecan_dsdlc unchanged:

| Board | Stock flash / static RAM | sfwa-dronecan flash / static RAM | DroneCAN code, stock → sfwa |
| --- | --- | --- | --- |
| MatekL431-Periph | 207,816 / 30,668 B | 208,328 / 30,868 B | 10,042 → 10,361 B |
| CubeOrange-periph | 304,372 / 125,120 B | 306,512 / 125,380 B | 9,974 → 11,948 B |

On CAN FD only the types whose last field is a TAO-eligible array get a second, TAO-aware codec,
which is where most of the difference there comes from.

### Other tools

`python3 -m sfwa_dronecan compat --old OLD_DIRS --new NEW_DIRS` reports changed signatures,
IDs and maximum sizes between two DSDL trees.

## Layout

| Path | Contents |
| --- | --- |
| `c/core/` | The hand-written core: public API, schema access, float16, interpreter, transport, node services, libcanard shim, bootloader transport |
| `python/sfwa_dronecan/` | DSDL frontend, schema blob and amalgamation emitters, value-list conversion, CLI |
| `tests/` | Compiler and configuration tests, round trips, fast path vs interpreter, bootloader transport, sanitizer robustness, dsdlc compatibility (libcanard examples and C++ wrapper loopback, on libcanard and on the shim; byte-for-byte against dsdlc), size selection, transport vectors and virtual-bus scenarios, node services |
| `tools/measure_size.py` | Cortex-M0/M4 flash: interpreter, fast path, and dsdlc + libcanard |
| `tools/measure_speed.py` | Host encode/decode time: interpreter, fast path, views, and dsdlc + libcanard |
| `tools/measure_node.py` | Cortex-M0/M4 flash of the transport (against libcanard) and of a node with the services |
| `tools/measure_bootloader.py` | Cortex-M0/M4 flash of the bootloader profile; fails if libc or soft-float links |
| `benchmarks/` | Measurements on hardware: speed, flash and RAM against libcanard and libuavcan on a Cortex-M0 |
| `conformance/` | Phase 0 conformance suite; now also runs the new library |

## Testing

```bash
python3 conformance/run.py
```

```bash
python3 -m unittest discover -s tests
```

The conformance run comes first: it fetches the pinned DSDL repository and upstream libraries
the tests use. The selection test needs `arm-none-eabi-gcc` and skips without it.
