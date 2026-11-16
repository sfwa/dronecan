# DroneCAN conformance report (Phase 0)

Generated 2026-11-17 by `conformance/run.py`. It measures pydronecan, libcanard with dronecan_dsdlc output, and libuavcan against the [DroneCAN specification](https://dronecan.github.io/Specification/1._Introduction/) and the rules adopted in the design doc where the spec is silent. Vectors are written by hand from those rules (`make_vectors.py`); no expected value comes from an implementation under test.

The last five columns are the new library: the interpreter through its struct tier and its value-list tier, the generated fast path, and fast-path view decoding (decode only, so encode halves show n/a). Transport cases run the libcanard transport harness unchanged against the new library's libcanard shim (no libcanard sources linked), so they test its transport; every tier shares it, so the four C columns show the same transport results. The bootloader transport profile is tested separately in the repository tests. The Python column is the pydronecan-compatible `dronecan` package: pydronecan's own harness run unchanged on it for serialization, and its Node (receiving through the C transport) for transport.

Receive policy: a receiver accepts a sender's deviation wherever the message can still be stored faithfully (trailing bytes, a partial TAO item, a transfer mixing CAN FD and classic frames), and rejects it otherwise (a union tag or array length out of range, a short payload). Senders never deviate.

| Upstream | Commit |
| --- | --- |
| [dronecan/DSDL](https://github.com/dronecan/DSDL/tree/b4653c7abc3c47cb31b16efa24ea755232774756) | `b4653c7abc3c` |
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
| Data type signatures | 179 | 177 of 177 match, 2 not loaded | 179 of 179 match | 179 of 179 match | 179 of 179 match | 179 of 179 match | 179 of 179 match | 179 of 179 match | 177 of 177 match, 2 not loaded |

For 7 cases in libcanard and 7 in libuavcan the input cannot be stored in the native field type (for example -1 in a `uint8_t`, or 1e39 in a `float`), so only the decode half runs and counts.

## Deviations

Each failing case is assigned to a root cause below. A root cause lists only the libraries whose cases actually failed in this run.

| Deviation | Spec reference | Libraries | Cases |
| --- | --- | --- | --- |
| Saturated integers are masked, not clamped | Ch. 3, Cast mode | libcanard + dsdlc | 11 |
| Saturated float16 overflows to infinity | Ch. 3, Cast mode | libcanard + dsdlc | 3 |
| Saturated floats clamp infinity | Ch. 3, Cast mode | pydronecan | 3 |
| Truncated float16 overflows before rounding | Ch. 3, Cast mode (ambiguous) | pydronecan, libuavcan | 1 |
| No TAO for the last element of an array of structures | Ch. 3, Dynamic arrays (example X) | libcanard + dsdlc | 2 |
| An empty payload is rejected when it is only a TAO array of structures | Ch. 3, Dynamic arrays (TAO rule 3) | libcanard + dsdlc | 1 |
| Arrays longer than their maximum are accepted | Ch. 3 (silent); design rule 7 | pydronecan | 2 |
| Trailing bytes on classic CAN are rejected | Ch. 3 (silent); receive policy | libcanard + dsdlc | 2 |
| A TAO array ending in a partial item is rejected | Ch. 3 (silent); receive policy | pydronecan, libcanard + dsdlc | 1 |
| Repeated single-frame transfers are delivered twice | Ch. 4.1, Reception | pydronecan, libcanard + dsdlc | 1 |
| Transfers mixing CAN FD and classic frames are rejected | Ch. 4.4 (silent); receive policy | pydronecan | 1 |

**Saturated integers are masked, not clamped.** dsdlc never reads the cast mode; `canardEncodeScalar` keeps the low bits, so 200 in a saturated `uint7` encodes as 72 and 32767 in a saturated `int13` as -1.

- libcanard + dsdlc: `cast.sat_u7.max_plus_1`, `cast.sat_u7.200`, `cast.sat_i5.max_plus_1`, `cast.sat_i5.100`, `cast.sat_i5.min_minus_1`, `cast.sat_i5.-128`, `cast.sat_u12.max_plus_1`, `cast.sat_i13.max_plus_1`, `cast.sat_i13.32767`, `cast.sat_i13.min_minus_1`, `cast.sat_i13.-32768`

**Saturated float16 overflows to infinity.** `canardConvertNativeFloatToFloat16` has no saturation, so finite values beyond the float16 range become ±inf instead of ±65504.

- libcanard + dsdlc: `cast.sat_f16.65520`, `cast.sat_f16.70000`, `cast.sat_f16.neg70000`

**Saturated floats clamp infinity.** `transport.cast()` clamps any value above the range, including ±inf, to ±max. The spec says infinity is preserved.

- pydronecan: `cast.sat_f16.inf`, `cast.sat_f16.neg_inf`, `cast.sat_f32.inf`

**Truncated float16 overflows before rounding.** Values above 65504 become infinity even when they round down to 65504 (65519 encodes as +inf). The spec says only that "overflow during downcasting" gives infinity.

- pydronecan: `cast.trunc_f16.65519`
- libuavcan: `cast.trunc_f16.65519`

**No TAO for the last element of an array of structures.** dsdlc passes `false` (or `tao && i==len`, which is never true inside its loop) to the last element, so the element keeps a length field that pydronecan and libuavcan omit. Spec example X shows TAO applied. Encoding and decoding both disagree with the other two libraries on classic CAN.

- libcanard + dsdlc: `spec.X.classic`, `tao.static_tail.classic`

**An empty payload is rejected when it is only a TAO array of structures.** dsdlc bounds its TAO item loop with `(payload_len*8)-7` in unsigned arithmetic, so a zero-length payload wraps to about 2^32 bits, the loop reads past the end and the decode fails. Zero items is a valid TAO array. Seen in the published DSDL as an empty `uavcan.equipment.actuator.ArrayCommand` or `uavcan.equipment.indication.LightsCommand`.

- libcanard + dsdlc: `spec.Z.empty.classic`

**Arrays longer than their maximum are accepted.** pydronecan decodes a length field above the maximum, and keeps reading TAO items past the maximum.

- pydronecan: `dec.array_len`, `dec.tao_over_max`

**Trailing bytes on classic CAN are rejected.** dsdlc requires the decoded length to equal the payload length exactly on classic CAN. The spec is silent; the receive policy accepts the message.

- libcanard + dsdlc: `dec.trailing.bit_order`, `dec.trailing.padded`

**A TAO array ending in a partial item is rejected.** Both reject the whole message; the receive policy keeps the complete items and drops the partial one, as libuavcan does.

- pydronecan: `dec.tao_partial`
- libcanard + dsdlc: `dec.tao_partial`

**Repeated single-frame transfers are delivered twice.** libcanard delivers single-frame transfers before checking the transfer ID against the receiver state. pydronecan keeps no receiver state at all (its TransferManager only reassembles frames).

- pydronecan: `rx.duplicate`
- libcanard + dsdlc: `rx.duplicate`

**Transfers mixing CAN FD and classic frames are rejected.** pydronecan switches TAO off for the whole transfer when any frame is CAN FD, so the classic-encoded payload fails to decode. The receive policy accepts such transfers.

- pydronecan: `rx.fd.mixed`

## Spec issues the suite exposed

| Issue | Evidence | Proposed rule |
| --- | --- | --- |
| "Minimum bit length" is never defined. Examples E and X only work if a dynamic array counts as zero bits. | All three libraries count it as zero; every chapter 3 example passes on that basis. | Define it: a dynamic array counts as zero bits for the TAO test. (Replaces the design doc's earlier rule 5 and issue 2.) |
| No float16 rounding mode. | All three libraries round ties away from zero (cases `*.tie_*`). | Settled: ties away from zero, matching every deployed node. |
| "Overflow" for truncated floats is ambiguous: before or after rounding? | pydronecan and libuavcan give +inf for 65519 in a truncated float16; libcanard gives 65504. | Overflow means the rounded result exceeds the range (IEEE behaviour). |
| `OVERRIDE_SIGNATURE` is not in the spec, but 27 types in the DSDL repository use it. | Their published signature differs from the one their definition produces; all three libraries honour the directive. | Document the directive in chapter 3, or fix the vendor definitions. |

## Exposure in the published DSDL

Computed from the 126 types with a default data type ID in the DSDL repository.

- **dsdlc TAO deviation:** 0 type(s) reach an array of structures whose last element is encoded differently: none.
- **libcanard integer masking:** 40 type(s) contain a saturated integer narrower than its C type; out-of-range values in these wrap instead of clamping.
- **float16 behaviour:** 41 type(s) contain float16 fields.
- **OVERRIDE_SIGNATURE:** `com.himark.servo.ServoCmd`, `com.himark.servo.ServoInfo`, `com.hobbywing.esc.GetEscID`, `com.hobbywing.esc.GetMaintenanceInformation`, `com.hobbywing.esc.GetMajorConfig`, `com.hobbywing.esc.RawCommand`, `com.hobbywing.esc.SelfTest`, `com.hobbywing.esc.SetAngle`, `com.hobbywing.esc.SetBaud`, `com.hobbywing.esc.SetDirection`, `com.hobbywing.esc.SetID`, `com.hobbywing.esc.SetLED`, `com.hobbywing.esc.SetReportingFrequency`, `com.hobbywing.esc.SetThrottleSource`, `com.hobbywing.esc.StatusMsg1`, `com.hobbywing.esc.StatusMsg2`, `com.hobbywing.esc.StatusMsg3`, `com.tmotor.esc.FocCtrl`, `com.tmotor.esc.PUSHCAN`, `com.tmotor.esc.PUSHSCI`, `com.tmotor.esc.ParamCfg`, `com.tmotor.esc.ParamGet`, `com.xacti.CopterAttStatus`, `com.xacti.GimbalAttitudeStatus`, `com.xacti.GimbalControlData`, `com.xacti.GnssStatus`, `com.xacti.GnssStatusReq`.

## Signatures

Every library's compiled-in data type signature was compared with an independent implementation of the chapter 3 algorithm (`lib/dsdl_mini.py`). dsdlc and libuavcan both use pydronecan's parser to compute signatures, so this independent check is the only one of the three that is not circular.

- pydronecan: 177 checked, 0 mismatches. Not loaded: `mppt.OutputEnable`, `mppt.Stream` (pydronecan's default `load_dsdl` skips the `mppt` namespace).
- libcanard + dsdlc: 179 checked, 0 mismatches.
- libuavcan: 179 checked, 0 mismatches.
- sfwa-dronecan structs: 179 checked, 0 mismatches.
- sfwa-dronecan values: 179 checked, 0 mismatches.
- sfwa-dronecan fast path: 179 checked, 0 mismatches.
- sfwa-dronecan views: 179 checked, 0 mismatches.
- sfwa-dronecan Python: 177 checked, 0 mismatches. Not loaded: `mppt.OutputEnable`, `mppt.Stream` (pydronecan's default `load_dsdl` skips the `mppt` namespace).

## All cases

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

- `rx.missed_start`, pydronecan: Dropped because TransferManager ignores frames without a start; it keeps no transfer ID state.

## Method and limits

- **Serialization.** Each case encodes a value and decodes the expected bytes. pydronecan uses `CompoundValue._pack/_unpack` with TAO on for classic CAN and off for CAN FD, as its `Transfer` does. libcanard uses dsdlc's `_encode`/`_decode` built with `CANARD_ENABLE_CANFD=1` (which enables the TAO option). libuavcan uses the generated `encode`/`decode` over a `BitStream`, as `GenericSubscriber` does.
- **Transport.** pydronecan repeats `Node._recv_frame` (TransferManager, `Transfer.from_frames`, destination filter) and `Transfer.to_frames`. libcanard runs `canardHandleRxFrame` and `canardBroadcastObj`/`canardRequestOrRespondObj`. libuavcan runs its real `Dispatcher` with `TransferListener` and `TransferSender` over a mock driver and clock, built with `UAVCAN_SUPPORT_CANFD=1`.
- **CAN FD receive payloads** may include DLC padding; trailing zero bytes are allowed when comparing.
- **Anonymous transmit** compares the CAN ID without the 14 discriminator bits, which each library chooses.
- **Not covered yet:** redundant interfaces, transmit deadlines, abort-on-error for anonymous frames, transfers longer than their type allows (issue 11), the allocation and time-sync protocols.
