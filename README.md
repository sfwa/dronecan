# sfwa-dronecan

One C11 core and one Python package implementing DroneCAN, with the wire format written
down once and tested against the specification. MIT licence.

Status: DSDL compiler, schema blob, interpreter, generated fast path with views, and a bootloader
transport profile. The general transport, node services and the Python binding follow.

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

`python3 -m sfwa_dronecan compat --old OLD_DIRS --new NEW_DIRS` reports changed signatures,
IDs and maximum sizes between two DSDL trees.

## Layout

| Path | Contents |
| --- | --- |
| `c/core/` | The hand-written core: public API, schema access, float16, interpreter |
| `python/sfwa_dronecan/` | DSDL frontend, schema blob and amalgamation emitters, value-list conversion, CLI |
| `tests/` | Compiler and configuration tests, round trips, fast path vs interpreter, bootloader transport, sanitizer robustness |
| `tools/measure_size.py` | Cortex-M0/M4 flash comparison against dsdlc + libcanard |
| `tools/measure_bootloader.py` | Cortex-M0/M4 flash of the bootloader profile; fails if libc or soft-float links |
| `conformance/` | Phase 0 conformance suite; now also runs the new library |

## Testing

```bash
python3 conformance/run.py
```

```bash
python3 -m unittest discover -s tests
```

The conformance run comes first: it fetches the pinned DSDL repository the tests use.
