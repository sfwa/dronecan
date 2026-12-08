# DroneCAN Conformance Report

Generated 2026-11-26 by `conformance/run.py`. This report evaluates `pydronecan`, `libcanard` with `dronecan_dsdlc`, `libuavcan`, and `sfwa-dronecan` against the consolidated DroneCAN specification ([SPECIFICATION.md](SPECIFICATION.md)), including the decode and interoperability rules adopted where the upstream [DroneCAN specification](https://dronecan.github.io/Specification/1._Introduction/) is silent or ambiguous. Expected wire bytes are constructed directly from those rules in `make_vectors.py`; no expected output is derived from an implementation under test.

The final five columns report `sfwa-dronecan`: the interpreter via its C struct API, the interpreter via its value-list API, the generated fast-path codecs, fast-path view decoding (decode only; encode halves are marked `n/a`), and the `pydronecan`-compatible Python package. Transport vectors execute the `libcanard` transport harness unmodified against `sfwa-dronecan`'s `libcanard` shim (with no `libcanard` sources linked). Because all four C codec tiers share the same transport implementation, their transport columns are identical. The bootloader transport profile (`dc_tiny_*`) is verified separately in `tests/`. The Python column runs `pydronecan`'s serialization harness unmodified on `sfwa-dronecan`'s `dronecan` package and executes transport vectors through `Node` (backed by the C11 transport).

**Receive policy:** Receivers accept sender deviations whenever the decoded message remains unambiguous (trailing payload bytes on classic CAN, an incomplete trailing TAO element, or a multi-frame transfer mixing CAN FD and classic CAN frames). Receivers reject malformed payloads that cannot be represented within DSDL bounds (out-of-range union tags, out-of-range array lengths, and truncated payloads). Encoders emit strictly conforming wire representations.

| Upstream | Commit |
| --- | --- |
| [sfwa/DroneCAN-DSDL](https://github.com/sfwa/DroneCAN-DSDL/tree/a63c1cb6dc49d3950797f4eb61661f8f9677c0c2) | `a63c1cb6dc49` |
| [dronecan/pydronecan](https://github.com/dronecan/pydronecan/tree/092d09cb9e6b115e262efe4cb42f7b65e6054f26) | `092d09cb9e6b` |
| [dronecan/dronecan_dsdlc](https://github.com/dronecan/dronecan_dsdlc/tree/431170fa4bfe2212b516b8f33bdc796267907f1c) | `431170fa4bfe` |
| [dronecan/libcanard](https://github.com/dronecan/libcanard/tree/601ed35467e0ac38819df17cd7c918de19f62d58) | `601ed35467e0` |
| [dronecan/libuavcan](https://github.com/dronecan/libuavcan/tree/dce2d4e7d8f41348e571481cd2e4788ac8af900d) | `dce2d4e7d8f4` |
| [dronecan/pydronecan](https://github.com/dronecan/pydronecan/tree/19fdf2e5b383243ccdb1094edae0603cf11469e8) (libuavcan's DSDL parser) | `19fdf2e5b383` |

## Summary

| Area | Cases | pydronecan | libcanard + dsdlc | libuavcan | sfwa-dronecan structs | sfwa-dronecan values | sfwa-dronecan fast path | sfwa-dronecan views | sfwa-dronecan Python |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Spec chapter 3 examples | 26 | 26 pass, 0 fail | 24 pass, 2 fail | 26 pass, 0 fail | 26 pass, 0 fail | 26 pass, 0 fail | 26 pass, 0 fail | 26 pass, 0 fail | 26 pass, 0 fail |
| TAO beyond the examples | 16 | 16 pass, 0 fail | 15 pass, 1 fail | 16 pass, 0 fail | 16 pass, 0 fail | 16 pass, 0 fail | 16 pass, 0 fail | 16 pass, 0 fail | 16 pass, 0 fail |
| Integer cast modes | 33 | 33 pass, 0 fail | 22 pass, 11 fail | 33 pass, 0 fail | 33 pass, 0 fail | 33 pass, 0 fail | 33 pass, 0 fail | 33 pass, 0 fail | 33 pass, 0 fail |
| float16 conversion | 32 | 29 pass, 3 fail | 29 pass, 3 fail | 31 pass, 1 fail | 32 pass, 0 fail | 32 pass, 0 fail | 32 pass, 0 fail | 30 pass, 0 fail, 2 n/a | 32 pass, 0 fail |
| float32 / float64 | 11 | 10 pass, 1 fail | 11 pass, 0 fail | 11 pass, 0 fail | 11 pass, 0 fail | 11 pass, 0 fail | 11 pass, 0 fail | 11 pass, 0 fail | 11 pass, 0 fail |
| Decode rules | 13 | 10 pass, 3 fail | 10 pass, 3 fail | 13 pass, 0 fail | 13 pass, 0 fail | 13 pass, 0 fail | 13 pass, 0 fail | 13 pass, 0 fail | 13 pass, 0 fail |
| Transmission | 9 | 9 pass, 0 fail | 9 pass, 0 fail | 9 pass, 0 fail | 9 pass, 0 fail | 9 pass, 0 fail | 9 pass, 0 fail | 9 pass, 0 fail | 9 pass, 0 fail |
| Reception | 16 | 14 pass, 2 fail | 15 pass, 1 fail | 16 pass, 0 fail | 16 pass, 0 fail | 16 pass, 0 fail | 16 pass, 0 fail | 16 pass, 0 fail | 16 pass, 0 fail |
| Data type signatures | 179 | 177 of 177 match, 2 not loaded | 179 of 179 match | 179 of 179 match | 179 of 179 match | 179 of 179 match | 179 of 179 match | 179 of 179 match | 179 of 179 match |

In 7 cases for `libcanard` and 7 cases for `libuavcan`, the test input cannot be represented in the native C/C++ field type (for example, `-1` in `uint8_t` or `1e39` in `float`), so only the decode half is executed and scored.

## Deviations

Each failing test case is categorized by root cause below. Each row lists only the libraries that failed during this run.

| Deviation | Spec reference | Libraries | Cases |
| --- | --- | --- | --- |
| Saturated integers are masked instead of clamped | Ch. 3, Cast mode | libcanard + dsdlc | 11 |
| Saturated float16 overflows to infinity | Ch. 3, Cast mode | libcanard + dsdlc | 3 |
| Saturated floats clamp infinity | Ch. 3, Cast mode | pydronecan | 3 |
| Truncated float16 overflows before rounding | Ch. 3, Cast mode (ambiguous) | pydronecan, libuavcan | 1 |
| TAO omitted on the final element of an array of structures | Ch. 3, Dynamic arrays (Example X) | libcanard + dsdlc | 2 |
| Empty payload rejected for a TAO array of structures | Ch. 3, Dynamic arrays (TAO rule 3) | libcanard + dsdlc | 1 |
| Dynamic arrays exceeding DSDL max length are accepted | Ch. 3 (unspecified); receive policy | pydronecan | 2 |
| Trailing payload bytes on classic CAN are rejected | Ch. 3 (unspecified); receive policy | libcanard + dsdlc | 2 |
| TAO array with an incomplete trailing element is rejected | Ch. 3 (unspecified); receive policy | pydronecan, libcanard + dsdlc | 1 |
| Duplicate single-frame transfers are delivered twice | Ch. 4.1, Reception | pydronecan, libcanard + dsdlc | 1 |
| Multi-frame transfers mixing CAN FD and classic CAN frames are rejected | Ch. 4.4 (unspecified); receive policy | pydronecan | 1 |

**Saturated integers are masked instead of clamped.** `dronecan_dsdlc` ignores DSDL cast modes, and `canardEncodeScalar` truncates to the low bits. Consequently, `200` in a saturated `uint7` encodes as `72`, and `32767` in a saturated `int13` encodes as `-1`.

- libcanard + dsdlc: `cast.sat_u7.max_plus_1`, `cast.sat_u7.200`, `cast.sat_i5.max_plus_1`, `cast.sat_i5.100`, `cast.sat_i5.min_minus_1`, `cast.sat_i5.-128`, `cast.sat_u12.max_plus_1`, `cast.sat_i13.max_plus_1`, `cast.sat_i13.32767`, `cast.sat_i13.min_minus_1`, `cast.sat_i13.-32768`

**Saturated float16 overflows to infinity.** `canardConvertNativeFloatToFloat16` does not implement saturated mode, so finite values exceeding the binary16 range encode as ±inf instead of ±65504.

- libcanard + dsdlc: `cast.sat_f16.65520`, `cast.sat_f16.70000`, `cast.sat_f16.neg70000`

**Saturated floats clamp infinity.** `transport.cast()` clamps any value outside the finite range, including ±inf, to ±max. The specification requires infinities to be preserved.

- pydronecan: `cast.sat_f16.inf`, `cast.sat_f16.neg_inf`, `cast.sat_f32.inf`

**Truncated float16 overflows before rounding.** Finite inputs greater than 65504 convert to infinity even when rounding yields 65504 (for example, `65519` encodes as `+inf`). The upstream specification states only that "overflow during downcasting" produces infinity without specifying pre- or post-rounding evaluation.

- pydronecan: `cast.trunc_f16.65519`
- libuavcan: `cast.trunc_f16.65519`

**TAO omitted on the final element of an array of structures.** `dronecan_dsdlc` passes `false` (or `tao && i == len`, which is always false inside `0..len-1`) when processing the final element of a struct array, retaining a length prefix that `pydronecan` and `libuavcan` omit. Chapter 3 Example X requires TAO on that element. Both encoding and decoding disagree with the other libraries on classic CAN.

- libcanard + dsdlc: `spec.X.classic`, `tao.static_tail.classic`

**Empty payload rejected for a TAO array of structures.** `dronecan_dsdlc` bounds its TAO decode loop with `(payload_len * 8) - 7` using unsigned arithmetic. For a zero-byte payload, this underflows to `UINT32_MAX - 6`, causing out-of-bounds reads and decode failure. Zero elements is a valid TAO array (for example, an empty `uavcan.equipment.actuator.ArrayCommand` or `uavcan.equipment.indication.LightsCommand`).

- libcanard + dsdlc: `spec.Z.empty.classic`

**Dynamic arrays exceeding DSDL max length are accepted.** `pydronecan` accepts explicit length prefixes greater than the declared maximum and reads TAO elements past the maximum.

- pydronecan: `dec.array_len`, `dec.tao_over_max`

**Trailing payload bytes on classic CAN are rejected.** `dronecan_dsdlc` requires the decoded bit length to match the payload length exactly on classic CAN. The upstream specification is silent; the receive policy accepts trailing bytes.

- libcanard + dsdlc: `dec.trailing.bit_order`, `dec.trailing.padded`

**TAO array with an incomplete trailing element is rejected.** Both implementations reject the entire message. The receive policy retains all complete elements and discards the incomplete trailing bits, matching `libuavcan`.

- pydronecan: `dec.tao_partial`
- libcanard + dsdlc: `dec.tao_partial`

**Duplicate single-frame transfers are delivered twice.** `libcanard` delivers single-frame transfers before checking transfer ID deduplication state. `pydronecan` maintains no per-stream receiver state (`TransferManager` performs reassembly only).

- pydronecan: `rx.duplicate`
- libcanard + dsdlc: `rx.duplicate`

**Multi-frame transfers mixing CAN FD and classic CAN frames are rejected.** `pydronecan` disables TAO for the entire transfer whenever any constituent frame uses CAN FD, causing classic-encoded payloads to fail decoding. The receive policy accepts mixed-format transfers.

- pydronecan: `rx.fd.mixed`

## Specification Gaps and Ambiguities

| Issue | Empirical evidence | Adopted rule |
| --- | --- | --- |
| "Minimum bit length" for TAO eligibility is undefined. Chapter 3 Examples E and X require dynamic arrays to contribute zero bits. | All three upstream libraries count dynamic arrays as 0 bits; every Chapter 3 example passes under this rule. | A dynamic array contributes 0 bits to the enclosing type's minimum bit length for TAO eligibility. |
| No IEEE 754 binary16 rounding mode is specified. | All three upstream libraries round halfway cases away from zero (`*.tie_*`). | Round ties away from zero to match deployed DroneCAN nodes. |
| Overflow evaluation order for truncated floats is ambiguous (before vs. after rounding). | `pydronecan` and `libuavcan` encode `65519` as `+inf` in truncated `float16`; `libcanard` encodes `65504`. | Evaluate overflow after rounding, matching IEEE 754 behavior. |
| The `OVERRIDE_SIGNATURE` directive is omitted from the specification despite being used by 27 types in `dronecan/DSDL`. | Published wire signatures for those types differ from their normalized definitions; all three upstream libraries support the directive. | Document `@override_signature` / `OVERRIDE_SIGNATURE` in Chapter 3 (replaces the base DSDL signature prior to nested-type extension). |

## Impact on Published DSDL Types

Computed across the 126 types with default data type IDs in `dronecan/DSDL`.

- **`dronecan_dsdlc` TAO deviation:** 0 type(s) contain a trailing array of structures whose final element encodes differently: none.
- **`libcanard` integer masking:** 40 type(s) contain a saturated integer narrower than its C storage type; out-of-range inputs wrap modulo 2^N instead of clamping.
- **`float16` conversion:** 41 type(s) contain `float16` fields.
- **`OVERRIDE_SIGNATURE`:** `com.himark.servo.ServoCmd`, `com.himark.servo.ServoInfo`, `com.hobbywing.esc.GetEscID`, `com.hobbywing.esc.GetMaintenanceInformation`, `com.hobbywing.esc.GetMajorConfig`, `com.hobbywing.esc.RawCommand`, `com.hobbywing.esc.SelfTest`, `com.hobbywing.esc.SetAngle`, `com.hobbywing.esc.SetBaud`, `com.hobbywing.esc.SetDirection`, `com.hobbywing.esc.SetID`, `com.hobbywing.esc.SetLED`, `com.hobbywing.esc.SetReportingFrequency`, `com.hobbywing.esc.SetThrottleSource`, `com.hobbywing.esc.StatusMsg1`, `com.hobbywing.esc.StatusMsg2`, `com.hobbywing.esc.StatusMsg3`, `com.tmotor.esc.FocCtrl`, `com.tmotor.esc.PUSHCAN`, `com.tmotor.esc.PUSHSCI`, `com.tmotor.esc.ParamCfg`, `com.tmotor.esc.ParamGet`, `com.xacti.CopterAttStatus`, `com.xacti.GimbalAttitudeStatus`, `com.xacti.GimbalControlData`, `com.xacti.GnssStatus`, `com.xacti.GnssStatusReq`.

## Data Type Signatures

Each library's compiled data type signatures were verified against an independent implementation of the Chapter 3 signature algorithm (`lib/dsdl_mini.py`). Because `dronecan_dsdlc` and `libuavcan` reuse `pydronecan`'s parser to compute signatures, this reference check provides independent verification.

- pydronecan: 177 checked, 0 mismatches. Not loaded: `mppt.OutputEnable`, `mppt.Stream` (`pydronecan`'s default `load_dsdl` omits the `mppt` namespace).
- libcanard + dsdlc: 179 checked, 0 mismatches.
- libuavcan: 179 checked, 0 mismatches.
- sfwa-dronecan structs: 179 checked, 0 mismatches.
- sfwa-dronecan values: 179 checked, 0 mismatches.
- sfwa-dronecan fast path: 179 checked, 0 mismatches.
- sfwa-dronecan views: 179 checked, 0 mismatches.
- sfwa-dronecan Python: 179 checked, 0 mismatches.

## Complete Vector Results

| Case | Rule | pydronecan | libcanard + dsdlc | libuavcan | sfwa-dronecan structs | sfwa-dronecan values | sfwa-dronecan fast path | sfwa-dronecan views | sfwa-dronecan Python |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| `spec.bit_order` | Scalar bit layout (chapter 3 figure) | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.union` | Union encoding (chapter 3 example: 01000001 11000000) | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.union.a` | Union encoding | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.union.c` | Union encoding | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.A.classic` | TAO rule 3 (example A); CAN FD disables TAO | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.A.fd` | TAO rule 3 (example A); CAN FD disables TAO | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.A.empty.classic` | TAO rule 3 with zero items | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.A.empty.fd` | TAO rule 3 with zero items | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.B.classic` | Example B: items under 8 bits keep the length field | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.B.fd` | Example B: items under 8 bits keep the length field | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.C.classic` | Example C: array not last keeps the length field | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.C.fd` | Example C: array not last keeps the length field | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.D.classic` | Example D: bool items keep the length field | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.D.fd` | Example D: bool items keep the length field | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.E.classic` | Example E: root.D counts as zero bits, so no TAO | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.E.fd` | Example E: root.D counts as zero bits, so no TAO | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.Z.classic` | Example Z: outer array TAO, inner arrays keep length fields | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.Z.fd` | Example Z: outer array TAO, inner arrays keep length fields | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.Z.empty.classic` | Example Z with zero items (empty payload under TAO) | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `spec.Z.empty.fd` | Example Z with zero items (empty payload under TAO) | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.Y.classic` | Example Y: no TAO anywhere | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.Y.fd` | Example Y: no TAO anywhere | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.Q.classic` | Example Q: float64 tail array | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.Q.fd` | Example Q: float64 tail array | pass | pass | pass | pass | pass | pass | pass | pass |
| `spec.X.classic` | Example X / TAO rule 4: last item of a length-prefixed array gets TAO | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `spec.X.fd` | Example X / TAO rule 4: last item of a length-prefixed array gets TAO | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.static_tail.classic` | TAO rule 2: last element of a static array gets TAO | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `tao.static_tail.fd` | TAO rule 2: last element of a static array gets TAO | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.nested_tail.classic` | TAO rule 1: last field that is a structure passes TAO in | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.nested_tail.fd` | TAO rule 1: last field that is a structure passes TAO in | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.union_tail.classic` | TAO rule 1: union passes TAO to its selected field (spec issue 4) | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.union_tail.fd` | TAO rule 1: union passes TAO to its selected field (spec issue 4) | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.union_scalar.classic` | Union scalar member | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.union_scalar.fd` | Union scalar member | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.u16.classic` | TAO rule 3 with 16-bit items | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.u16.fd` | TAO rule 3 with 16-bit items | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.u16.empty.classic` | TAO rule 3 with zero items and nothing before the array: an empty payload | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.u16.empty.fd` | TAO rule 3 with zero items and nothing before the array: an empty payload | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.service_request.classic` | TAO in a service request | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.service_request.fd` | TAO in a service request | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.service_response.classic` | TAO in a union service response | pass | pass | pass | pass | pass | pass | pass | pass |
| `tao.service_response.fd` | TAO in a union service response | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_u7.max` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_u7.max_plus_1` | Cast mode | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.sat_u7.200` | Cast mode | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.sat_u7.255` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_u7.neg` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_u7.zero` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_u7.max` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_u7.max_plus_1` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_u7.200` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_u7.255` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_i5.max` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_i5.max_plus_1` | Cast mode | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.sat_i5.100` | Cast mode | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.sat_i5.min` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_i5.min_minus_1` | Cast mode | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.sat_i5.-128` | Cast mode | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.trunc_i5.max_plus_1` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_i5.100` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_i5.min_minus_1` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_u12.max` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_u12.max_plus_1` | Cast mode | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.sat_u12.65535` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_i13.max` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_i13.max_plus_1` | Cast mode | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.sat_i13.32767` | Cast mode | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.sat_i13.min` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_i13.min_minus_1` | Cast mode | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.sat_i13.-32768` | Cast mode | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.sat_u32.max` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_u32.max_plus_1` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.bool.true` | Cast mode | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.bool.two` | Cast mode: bool (issue 5) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.u64_i64` | Full-width 64-bit scalars | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.f64` | float64 | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.one` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.one` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.max` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.max` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.65519` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.65519` | Cast mode / float16 rounding: ties away from zero (settled) | **FAIL** | pass | **FAIL** | pass | pass | pass | pass | pass |
| `cast.sat_f16.65520` | Cast mode / float16 rounding: ties away from zero (settled) | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.65520` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.70000` | Cast mode / float16 rounding: ties away from zero (settled) | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.70000` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.neg70000` | Cast mode / float16 rounding: ties away from zero (settled) | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.neg70000` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.inf` | Cast mode / float16 rounding: ties away from zero (settled) | **FAIL** | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.inf` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.neg_inf` | Cast mode / float16 rounding: ties away from zero (settled) | **FAIL** | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.neg_inf` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.neg_zero` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.neg_zero` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.tenth` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.tenth` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.tie_1` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.tie_1` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.tie_2` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.tie_2` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.subnormal_min` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.subnormal_min` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.subnormal_tie_1` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.subnormal_tie_1` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.subnormal_tie_2` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f16.subnormal_tie_2` | Cast mode / float16 rounding: ties away from zero (settled) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f16.nan` | NaN passes through (issue 5) | pass | pass | pass | pass | pass | pass | n/a | pass |
| `cast.trunc_f16.nan` | NaN passes through | pass | pass | pass | pass | pass | pass | n/a | pass |
| `cast.sat_f32.one` | Cast mode: float32 (issue 5) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f32.one` | Cast mode: float32 | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f32.tenth` | Cast mode: float32 (issue 5) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f32.tenth` | Cast mode: float32 | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f32.1e39` | Cast mode: float32 (issue 5) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f32.1e39` | Cast mode: float32 | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f32.neg1e39` | Cast mode: float32 (issue 5) | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f32.neg1e39` | Cast mode: float32 | pass | pass | pass | pass | pass | pass | pass | pass |
| `cast.sat_f32.inf` | Cast mode: float32 (issue 5) | **FAIL** | pass | pass | pass | pass | pass | pass | pass |
| `cast.trunc_f32.inf` | Cast mode: float32 | pass | pass | pass | pass | pass | pass | pass | pass |
| `dec.short.bit_order` | Short payload is an error | pass | pass | pass | pass | pass | pass | pass | pass |
| `dec.short.f64` | Short payload is an error | pass | pass | pass | pass | pass | pass | pass | pass |
| `dec.union_tag` | Union tag >= N is an error | pass | pass | pass | pass | pass | pass | pass | pass |
| `dec.array_len` | Array length above maximum is an error | **FAIL** | pass | pass | pass | pass | pass | pass | pass |
| `dec.tao_over_max` | TAO array with more items than its maximum is an error | **FAIL** | pass | pass | pass | pass | pass | pass | pass |
| `dec.tao_partial` | TAO array ending in a partial item: accepted, partial item dropped (receive policy) | **FAIL** | **FAIL** | pass | pass | pass | pass | pass | pass |
| `dec.trailing.bit_order` | Trailing bytes on classic CAN are accepted (receive policy) | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `dec.trailing.padded` | Trailing bytes on classic CAN are accepted (receive policy) | pass | **FAIL** | pass | pass | pass | pass | pass | pass |
| `dec.void_bits` | Void bits are ignored on decode | pass | pass | pass | pass | pass | pass | pass | pass |
| `dec.pad_bits` | Final padding bits are ignored on decode | pass | pass | pass | pass | pass | pass | pass | pass |
| `dec.fd_padding` | CAN FD: trailing DLC padding is ignored | pass | pass | pass | pass | pass | pass | pass | pass |
| `dec.fd_tail_array` | CAN FD: length field used, padding ignored | pass | pass | pass | pass | pass | pass | pass | pass |
| `dec.tao_exact` | TAO array filled to its maximum | pass | pass | pass | pass | pass | pass | pass | pass |
| `tx.single` | Single-frame message (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `tx.multi` | Multi-frame message: CRC, toggle, tail bytes (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `tx.multi_exact` | Multi-frame message filling its last frame (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `tx.request` | Service request CAN ID (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `tx.response` | Service response CAN ID (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `tx.anonymous` | Anonymous message: zero source, 2 DTID bits (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `tx.fd.small` | CAN FD frame up to 8 bytes, no padding (4.4) | pass | pass | pass | pass | pass | pass | pass | pass |
| `tx.fd.single` | CAN FD single frame with DLC padding (4.4, issue 15) | pass | pass | pass | pass | pass | pass | pass | pass |
| `tx.fd.multi` | CAN FD multi-frame, padding in CRC (4.4, issue 15) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.single` | Single-frame message (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.multi` | Multi-frame reassembly and CRC (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.bad_crc` | Bad transfer CRC is dropped (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.bad_toggle` | Wrong toggle bit drops the transfer (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.missed_start` | Transfer without its first frame is dropped (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.wrong_tid_mid` | Frame with another transfer ID breaks the transfer (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.duplicate` | Repeated transfer ID within 2 s is dropped (4.1) | **FAIL** | **FAIL** | pass | pass | pass | pass | pass | pass |
| `rx.tid_wrap` | Transfer ID wraps from 31 to 0 (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.tid_timeout` | Same transfer ID after the 2 s timeout is accepted (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.anon_two_senders` | Anonymous transfers bypass receiver state (issue 13) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.service_to_us` | Service request addressed to this node (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.service_not_us` | Service request for another node is ignored (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.interleaved` | Concurrent multi-frame transfers from two nodes (4.1) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.fd.single` | CAN FD single frame with padding (4.4) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.fd.multi` | CAN FD multi-frame, padding in CRC (4.4, issue 15) | pass | pass | pass | pass | pass | pass | pass | pass |
| `rx.fd.mixed` | Transfer mixing CAN FD and classic frames is accepted (receive policy) | **FAIL** | pass | pass | pass | pass | pass | pass | pass |

### Failure details

- `spec.Z.empty.classic`, libcanard + dsdlc: decode error: decode returned true
- `spec.X.classic`, libcanard + dsdlc: encoded 2102000000000001C07FE08000000000000010000000000000021000, expected 2102000000000001C07FE000000000000008000000000000010800; decode error: decode returned true
- `tao.static_tail.classic`, libcanard + dsdlc: encoded 011020320405, expected 011020304050; decode error: decode returned true
- `cast.sat_u7.max_plus_1`, libcanard + dsdlc: encoded 00, expected FE
- `cast.sat_u7.200`, libcanard + dsdlc: encoded 90, expected FE
- `cast.sat_i5.max_plus_1`, libcanard + dsdlc: encoded 80, expected 78
- `cast.sat_i5.100`, libcanard + dsdlc: encoded 20, expected 78
- `cast.sat_i5.min_minus_1`, libcanard + dsdlc: encoded 78, expected 80
- `cast.sat_i5.-128`, libcanard + dsdlc: encoded 00, expected 80
- `cast.sat_u12.max_plus_1`, libcanard + dsdlc: encoded 0000, expected FFF0
- `cast.sat_i13.max_plus_1`, libcanard + dsdlc: encoded 0080, expected FF78
- `cast.sat_i13.32767`, libcanard + dsdlc: encoded FFF8, expected FF78
- `cast.sat_i13.min_minus_1`, libcanard + dsdlc: encoded FF78, expected 0080
- `cast.sat_i13.-32768`, libcanard + dsdlc: encoded 0000, expected 0080
- `cast.trunc_f16.65519`, pydronecan: encoded 007C, expected FF7B
- `cast.trunc_f16.65519`, libuavcan: encoded 007C, expected FF7B
- `cast.sat_f16.65520`, libcanard + dsdlc: encoded 007C, expected FF7B
- `cast.sat_f16.70000`, libcanard + dsdlc: encoded 007C, expected FF7B
- `cast.sat_f16.neg70000`, libcanard + dsdlc: encoded 00FC, expected FFFB
- `cast.sat_f16.inf`, pydronecan: encoded FF7B, expected 007C
- `cast.sat_f16.neg_inf`, pydronecan: encoded FFFB, expected 00FC
- `cast.sat_f32.inf`, pydronecan: encoded FFFF7F7F, expected 0000807F
- `dec.array_len`, pydronecan: accepted, decoded {"foo": 1.0, "array": [0, 0, 0, 0, 0, 0, 0, 0, 0]}
- `dec.tao_over_max`, pydronecan: accepted, decoded {"foo": 1, "array": [2, 2, 2, 2, 2, 2, 2, 2, 2]}
- `dec.tao_partial`, pydronecan: rejected: ValueError: Not enough bits; need 16 but got 8
- `dec.tao_partial`, libcanard + dsdlc: rejected: decode returned true
- `dec.trailing.bit_order`, libcanard + dsdlc: rejected: decode returned true
- `dec.trailing.padded`, libcanard + dsdlc: rejected: decode returned true
- `rx.duplicate`, pydronecan: delivered 2 transfer(s) src 10 tid 3, src 10 tid 3, expected 1
- `rx.duplicate`, libcanard + dsdlc: delivered 2 transfer(s) src 10 tid 3, src 10 tid 3, expected 1
- `rx.fd.mixed`, pydronecan: delivered 0 transfer(s) , expected 1

### Notes on passing cases

- `rx.missed_start`, pydronecan: Dropped because `TransferManager` ignores frames without SOT set; no transfer ID state is tracked.

## Methodology and Scope Limits

- **Serialization.** Each codec vector tests both encoding from structured fields and decoding from expected wire bytes. `pydronecan` invokes `CompoundValue._pack()` / `_unpack()` with TAO enabled for classic CAN and disabled for CAN FD, matching `Transfer`. `libcanard` invokes `dronecan_dsdlc` `_encode()` / `_decode()` built with `CANARD_ENABLE_CANFD=1` (enabling the runtime TAO parameter). `libuavcan` invokes generated `encode()` / `decode()` over `BitStream`, matching `GenericSubscriber`.
- **Transport.** `pydronecan` executes `Node._recv_frame` (`TransferManager`, `Transfer.from_frames`, destination filtering) and `Transfer.to_frames`. `libcanard` executes `canardHandleRxFrame` and `canardBroadcastObj` / `canardRequestOrRespondObj`. `libuavcan` executes `Dispatcher`, `TransferListener`, and `TransferSender` over a mock CAN driver and clock with `UAVCAN_SUPPORT_CANFD=1`.
- **CAN FD receive payloads.** Received CAN FD payloads may contain zero-filled DLC padding bytes; trailing zero bytes are permitted during comparison.
- **Anonymous transmission.** Expected CAN IDs mask out the 14-bit discriminator field because discriminator generation is implementation-defined.
- **Current coverage limits.** This vector suite does not yet exercise redundant CAN interfaces, transmit deadlines, abort-on-error for anonymous frames, transfers exceeding the declared maximum type size, dynamic node ID allocation, or time synchronization.
