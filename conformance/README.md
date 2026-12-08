# DroneCAN Conformance Suite

This suite evaluates `pydronecan`, `libcanard` with `dronecan_dsdlc`, `libuavcan`, and `sfwa-dronecan` (all C codec tiers and Python bindings) against the consolidated DroneCAN specification ([SPECIFICATION.md](SPECIFICATION.md)), including the interoperability and decode policies documented for areas where the upstream specification is silent or ambiguous. The latest results are recorded in [REPORT.md](REPORT.md), and raw per-library outputs are stored in `results/`.

## Execution

```bash
python3 run.py
```

Requirements: Python 3.9 or later, a C11 compiler (`cc`), and a C++11 compiler (`c++`). Set `CC` and `CXX` to override the default compilers. The first run downloads the pinned upstream repositories into `build/upstream` and installs `empy` and `pexpect` (required only by `dronecan_dsdlc`) into `build/venv`. Subsequent runs can execute without network access:

```bash
python3 run.py --offline
```

## Directory Layout

| Path | Contents |
| --- | --- |
| `SPECIFICATION.md` | Consolidated DroneCAN specification (Chapters 1–8) with implementation notes, compatibility analysis, and clarifications for under-constrained items identified in `REPORT.md` |
| `REPORT.md` | Generated cross-library conformance report |
| `make_vectors.py` | Hand-authored test vector generator that specifies expected wire bytes explicitly and writes `vectors/*.json` |
| `vectors/serialization.json` | 127 serialization and deserialization vectors covering Chapter 3 examples, TAO, scalar cast modes, binary16 conversion, and decode rules |
| `vectors/transport.json` | 25 transport vectors covering frame layout, transfer CRC, toggle bits, transfer ID state, anonymous transfers, and CAN FD |
| `dsdl/root`, `dsdl/conformance` | Conformance-only DSDL definitions: Chapter 3 specification examples plus targeted cast-mode and TAO test types (IDs 22000+, service ID 250) |
| `lib/dsdl_mini.py` | Independent DSDL reference model: parser, bit-length computation, normalized definitions, and CRC-64-WE signatures |
| `lib/bits.py`, `lib/frames.py` | Scalar bit-packing and CAN/CAN FD frame-construction helpers used to author expected vectors |
| `lib/compare.py`, `lib/report.py` | Vector result comparator and `REPORT.md` / `results/summary.json` generator |
| `lib/fetch_upstream.py` | Pinned upstream repository commits and download utility |
| `harness/` | Per-library execution harnesses: Python for `pydronecan`, generated C for `libcanard` and `sfwa-dronecan`, and generated C++ for `libuavcan` |
| `results/` | Raw per-library JSON outputs and aggregated `summary.json` |

## Adding a Test Vector

1. Add a DSDL definition under `dsdl/` if no existing type exercises the target rule.
2. Add the test case and its expected wire representation to `make_vectors.py`.
3. Re-run `python3 run.py --offline`.

Any failing test case that does not match an existing root-cause classifier in `lib/report.py` is reported under **Unclassified failures** in `REPORT.md`.
