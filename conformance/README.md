# DroneCAN conformance suite (Phase 0)

Measures pydronecan, libcanard with dronecan_dsdlc output, and libuavcan against the
DroneCAN specification and the rules adopted in the design doc where the spec is silent.
The latest results are in [REPORT.md](REPORT.md); raw per-library results are in `results/`.

## Running

```bash
python3 run.py
```

Needs Python 3.9 or later, a C11 compiler (`cc`) and a C++11 compiler (`c++`); set `CC` and
`CXX` to override. The first run downloads the pinned upstream sources into `build/upstream`
and installs empy and pexpect (needed only by dronecan_dsdlc) into `build/venv`. Later runs
can skip the network:

```bash
python3 run.py --offline
```

## Layout

| Path | Contents |
| --- | --- |
| `make_vectors.py` | Authors every expected result by hand, field by field, and writes `vectors/*.json` |
| `vectors/serialization.json` | 127 encode/decode cases: spec examples, TAO, cast modes, float16, decode rules |
| `vectors/transport.json` | 25 transmit and receive cases: frames, CRC, toggle, transfer IDs, anonymous, CAN FD |
| `dsdl/root`, `dsdl/conformance` | Test-only types: the chapter 3 examples and focused cast-mode and TAO types (IDs 22000+, service 250) |
| `lib/dsdl_mini.py` | Independent DSDL model: parsing, bit lengths, normalized definitions, signatures |
| `lib/bits.py`, `lib/frames.py` | Scalar bit layout and frame building used to write expected values |
| `lib/compare.py`, `lib/report.py` | Result comparison and report generation |
| `lib/fetch_upstream.py` | Pinned upstream commits and the downloader |
| `harness/` | One harness per library: Python for pydronecan, generated C for libcanard, generated C++ for libuavcan |
| `results/` | Raw results per library and `summary.json` |

## Adding a case

Add it to `make_vectors.py` with its expected bytes written out explicitly, and add a DSDL
type under `dsdl/` if no existing type exercises the rule. Then run `python3 run.py --offline`.
A failing case that matches no root cause in `lib/report.py` is listed under
"Unclassified failures" in the report.
