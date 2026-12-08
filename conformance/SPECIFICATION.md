# DroneCAN Protocol Specification (Consolidated Reference)

- **Upstream source:** `https://github.com/dronecan/dronecan.github.io/tree/master/Specification` (commit `16bb2d07fe1afcfb3aafde44bdc40784f516d193`, Chapters 1–8)
- **Pinned DSDL baseline:** `sfwa/DroneCAN-DSDL` commit `a63c1cb6dc49d3950797f4eb61661f8f9677c0c2`
- **Companion documents:** [REPORT.md](REPORT.md) (cross-library conformance measurements), [README.md](README.md) (conformance harness usage)

This document consolidates the eight chapters of the upstream DroneCAN specification into a single reference and adds explicit clarifications, implementation notes, and cross-library compatibility analysis for every area where the upstream specification is silent, ambiguous, or self-contradictory as exposed by the conformance suite in [REPORT.md](REPORT.md).

Normative clarifications and implementation notes that supplement or resolve gaps in the upstream text are explicitly marked with **Specification Clarification** or **Implementation & Compatibility Note** blocks and are indexed in [Chapter 9](#9-implementation-compatibility-and-specification-gap-summary).

---

## Table of Contents

1. [Introduction](#1-introduction)
2. [Basic Concepts](#2-basic-concepts)
3. [Data Structure Description Language (DSDL)](#3-data-structure-description-language-dsdl)
4. [Transport Layers](#4-transport-layers)
   - [4.1 CAN Bus Transport Layer (Classic CAN / bxCAN)](#41-can-bus-transport-layer-classic-can--bxcan)
   - [4.2 UDP Bus Transport Layer](#42-udp-bus-transport-layer)
   - [4.3 MAVLink Bus Transport Layer](#43-mavlink-bus-transport-layer)
   - [4.4 CAN FD Bus Transport Layer](#44-can-fd-bus-transport-layer)
5. [Application-Level Conventions](#5-application-level-conventions)
6. [Application-Level Functions](#6-application-level-functions)
7. [Standard Data Types](#7-standard-data-types)
8. [Hardware Design Recommendations](#8-hardware-design-recommendations)
9. [Implementation, Compatibility, and Specification Gap Summary](#9-implementation-compatibility-and-specification-gap-summary)

---

## 1. Introduction

DroneCAN is a lightweight, decentralized communication protocol designed for aerospace and robotic systems over Controller Area Network (CAN) buses. Readers are expected to be familiar with ISO 11898-1 and ISO 11898-2 CAN bus operation.

### 1.1 Core Design Goals

- **Democratic peer network.** There is no master node; all nodes have equal communication rights, eliminating single points of failure.
- **Arbitrary-length payloads.** The transport layer performs transparent multi-frame segmentation and reassembly so applications can exchange structures exceeding a single CAN frame (such as GNSS navigation solutions or 3D vectors).
- **Redundant interfaces and redundant nodes.** The protocol natively supports doubly and triply redundant CAN buses and multiple nodes publishing identical message types under distinct node IDs.
- **High throughput and low latency.** Deterministic framing and priority arbitration support hard real-time control loops.
- **Minimal computational footprint.** The protocol targets both high-performance onboard computers and severely resource-constrained microcontrollers without requiring dynamic heap allocation.
- **Standardized application-level services.** Built-in DSDL definitions specify node health reporting, node discovery, parameter configuration, firmware update, network-wide time synchronization, and dynamic node ID allocation.
- **Open specification and reference implementations.** The specification is open and reference implementations are distributed under the MIT License.

### 1.2 Specification Evolution Policy

Within a major version, the standard DSDL set may be modified only as follows:

- Adding a new data type (with a non-conflicting default data type ID, if applicable).
- Modifying an existing data type in a backward-compatible manner.
- Deprecating an existing data type via a DSDL comment and mailing-list announcement. Deprecated types are maintained for at least two years before their default data type ID may be reused for an incompatible type.

### 1.3 Referenced Standards and Literature

- CiA 801: Automatic bit rate detection.
- CiA 103: Intrinsically safe capable physical layer.
- CiA 303-1: Cabling and connector pin assignment.
- IEEE 754: Standard for binary floating-point arithmetic.
- ISO 11898-1: CAN data link layer and physical signaling.
- ISO 11898-2: CAN high-speed medium access unit.
- ISO/IEC 10646:2014: Universal Coded Character Set (UCS).
- ISO/IEC 14882:2014: Programming Language C++.
- M. Gergeleit and H. Streich, *"Implementing a Distributed High-Resolution Real-Time Clock using the CAN-Bus"*.
- D. Ongaro and J. Ousterhout, *"In Search of an Understandable Consensus Algorithm (Extended Version)"* (Raft).

---

## 2. Basic Concepts

Each participant on a DroneCAN network is a *node* identified by a unique 7-bit *node ID* (`1..127`). Nodes communicate using two exchange primitives:

- **Message broadcasting** (publish/subscribe semantics; broadcast to all peers).
- **Service invocation** (peer-to-peer unicast request/response between a client and a server).

Each message or service payload conforms to a DSDL data structure identified on the wire by a numeric *data type ID* (DTID). Standard types carry fixed default DTIDs; vendor-specific or application-specific types may omit a default DTID and be assigned one at runtime. Because every broadcast carries both its DTID and its source node ID, redundant sensors or controllers can publish the same message type concurrently on the same bus.

Because DSDL definitions are statically typed with bounded array capacities, compilers and runtime libraries can compute exact worst-case payload sizes at compile time and operate entirely in static memory.

### 2.1 Message Broadcasting

A regular broadcast message carries:

| Field | Description |
| --- | --- |
| Payload | Serialized DSDL message structure |
| Data type ID | 16-bit identifier selecting the message schema (`0..65535`) |
| Source node ID | Node ID of the transmitting node (`1..127`) |
| Transfer ID | 5-bit wrapping counter incremented per `(transfer type, DTID, source node ID)` stream |

#### Anonymous Message Broadcasting

A node without an assigned node ID operates in *passive mode* and may transmit *anonymous messages* (used primarily for dynamic node ID allocation). An anonymous message uses source node ID `0`, must fit in a single CAN frame, restricts the message DTID to `0..3`, and embeds a 14-bit random discriminator in the CAN ID.

### 2.2 Service Invocation

A service invocation comprises a unicast *service request* from client to server followed by a unicast *service response* from server to client:

| Field | Description |
| --- | --- |
| Payload | Serialized DSDL request or response structure |
| Data type ID | 8-bit service type ID (`0..255`), identical in request and response |
| Client node ID | Source node ID in request; destination node ID in response (`1..127`) |
| Server node ID | Destination node ID in request; source node ID in response (`1..127`) |
| Transfer ID | 5-bit wrapping counter incremented per `(client, server, service DTID)` request stream and echoed verbatim in the response |

Clients match incoming responses to pending requests by `(DTID, client node ID, server node ID, transfer ID)`.

---

## 3. Data Structure Description Language (DSDL)

DSDL defines the wire layout, type compatibility signatures, and constants of DroneCAN messages and services.

### 3.1 File Hierarchy and Namespaces

Each `.uavcan` file defines either one message structure or one service pair (request and response). Filenames follow:

```text
[default_data_type_id.]<DataTypeName>.uavcan
```

Namespaces map directly to directory hierarchy:

```text
uavcan/                          # Root namespace
  protocol/                      # Nested namespace
    341.NodeStatus.uavcan        # Full name: uavcan.protocol.NodeStatus, default DTID 341
  Timestamp.uavcan               # Full name: uavcan.Timestamp, no default DTID (nested-only)
```

Rules:

- Full data type names join the root namespace, nested namespaces, and type name with `.` (for example, `uavcan.protocol.file.Read`) and must not exceed **80 characters**.
- Data type names are case-sensitive; names differing only in case should be avoided for portability across case-insensitive filesystems.
- Standard data types reside in root namespace `uavcan` (and DroneCAN community namespaces such as `dronecan`, `ardupilot`, `com`, `mppt`, `cuav`) and carry default DTIDs unless intended solely for nesting.
- Non-standard data types may omit a default DTID; if omitted, the DTID must be configured at runtime.
- Service data types cannot be nested inside other data structures.

### 3.2 Syntax

Each line of a DSDL file contains at most one attribute definition (field or constant) or one directive, optionally followed by a `#` line comment. Standard definitions should use LF (`\n`, `0x0A`) line endings; vendor definitions may use other line endings.

- **Message file:** zero or more attribute definitions, zero or more directives, and optional comments.
- **Service file:** zero or more request attributes, exactly one service response marker (`---` on its own line), zero or more response attributes, zero or more directives, and optional comments.

#### Attribute Definition Forms

Field definitions:

1. `[cast_mode] field_type field_name`
2. `[cast_mode] field_type[X] field_name` (static array of exactly `X` elements)
3. `[cast_mode] field_type[<X] field_name` (dynamic array of `0` to `X - 1` elements)
4. `[cast_mode] field_type[<=X] field_name` (dynamic array of `0` to `X` elements)
5. `voidX` (unnamed padding field of `1 <= X <= 64` bits; no cast mode permitted)

Constant definition:

1. `[cast_mode] constant_type constant_name = constant_initializer`

Rules:

- Nested types may be referenced by short name only within the exact same namespace; cross-namespace references require the full name.
- Array capacities must be at least 1 (`X >= 1` for `[X]` and `[<=X]`; `X >= 2` for `[<X]`). Multidimensional arrays are forbidden.
- Attribute names must be unique within a message or within each part (request or response) of a service. Request and response parts of the same service may reuse attribute names.

#### Constant Definitions

Constants must have a primitive scalar type (arrays and compound types are forbidden) and do not affect serialized layout or data type signatures. Allowed initializers are:

- Integer zero (`0`), non-zero-prefixed base-10 integer (`123`, `-12`), base-16 (`0x...`), base-2 (`0b...`), or base-8 (`0o...`), with optional leading `+` or `-`.
- Floating-point literal with fractional part and optional exponent (`15.75`, `1.575E1`, `-2.5e-3`). `NaN` and `±inf` are forbidden in constant definitions.
- Boolean `true` or `false`.
- Single ASCII character, escape sequence, or hex escape in single quotes (`'a'`, `'\x61'`, `'\n'`).

If converting the initializer to the constant's declared type loses data (integer overflow or floating-point overflow to infinity), the DSDL compiler must reject the definition.

> **Specification Clarification (Constant Initializer Grammar):**
> Constant initializers must be a single literal from the list above. Arithmetic expressions (such as `2 + 2` or `1 << 4`) and references to other constants are forbidden. An optional sign (`+` or `-`) must immediately precede the literal with no intervening whitespace. (The upstream Chapter 3 example `int32 FOO = - 42` is a typographical error; valid syntax is `-42`.)

#### Void Fields

`void1` through `void64` reserve `1..64` alignment bits. Encoders must write zero for all void bits. Decoders must ignore void bit values.

#### Directives

Directives begin with `@` followed by a case-sensitive keyword and optional space-separated arguments, with one historical exception (`OVERRIDE_SIGNATURE`).

- **`@union`**: Marks the enclosing message or service part as a tagged union. Must appear before the first attribute definition of that part. A union must declare at least two fields.
- **`OVERRIDE_SIGNATURE <hex64>`**:

> **Specification Clarification (`OVERRIDE_SIGNATURE` Directive — `REPORT.md` Gap #4):**
> The upstream specification omits `OVERRIDE_SIGNATURE`, yet 27 vendor types in `dronecan/DSDL` (across `com.himark.*`, `com.hobbywing.*`, `com.tmotor.*`, and `com.xacti.*`) rely on it. Syntax:
>
> ```text
> OVERRIDE_SIGNATURE 0x3413AC5D3E1DCBE3
> ```
>
> Unlike other directives, `OVERRIDE_SIGNATURE` has no leading `@`. Its single argument is a 64-bit hexadecimal literal prefixed with `0x`. A definition may contain at most one `OVERRIDE_SIGNATURE` directive. Standard types must not use it, and new vendor types should avoid it.
>
> **Semantics:** `OVERRIDE_SIGNATURE` replaces the type's *DSDL signature* (the CRC-64-WE of its normalized definition) prior to nested-type signature extension. If the type contains nested compound fields, the final *data type signature* is still computed by extending the overridden DSDL signature with each nested field's data type signature (matching `pydronecan`, `dronecan_dsdlc`, `libuavcan`, and `sfwa-dronecan`). `OVERRIDE_SIGNATURE` is stripped when forming the normalized definition.

### 3.3 Primitive Data Types

| Type | Bit width | C/C++ storage | Value range | Wire representation |
| --- | --- | --- | --- | --- |
| `bool` | 1 | `bool` | `{0, 1}` | 1 bit |
| `intX` | `2 <= X <= 64` | `int8_t` .. `int64_t` | `[-2^(X-1), 2^(X-1) - 1]` | Two's complement |
| `uintX` | `2 <= X <= 64` | `uint8_t` .. `uint64_t` | `[0, 2^X - 1]` | Unsigned binary |
| `float16` | 16 | `float` | `±65504` | IEEE 754 binary16 |
| `float32` | 32 | `float` | `±3.4028235e38` | IEEE 754 binary32 |
| `float64` | 64 | `double` | `±1.7976931348623157e308` | IEEE 754 binary64 |
| `voidX` | `1 <= X <= 64` | N/A | N/A | `X` zero bits on encode; ignored on decode |

### 3.4 Cast Modes and Floating-Point Conversion

Cast mode controls conversion from a host native value to the wire field representation. If omitted, `saturated` is the default.

- **`saturated` (default):**
  - Integers: clamps out-of-range values to `[min, max]` of the target bit width (for example, `0x44` to `uint4` yields `0x0F`).
  - `bool`: any non-zero value encodes as `1`; zero encodes as `0`.
  - Floating-point: finite values exceeding the representable range of the target format clamp to the largest finite value of the same sign (`±65504.0` for `float16`, `±FLT_MAX` for `float32`). Positive infinity, negative infinity, and `NaN` are preserved.
- **`truncated`:**
  - Integers: retains the `X` least significant bits (for example, `0x44` to `uint4` yields `0x04`).
  - `bool`: non-zero values encode as `1` (or low bit, depending on host boolean conversion; canonical DSDL `bool` fields use `saturated`).
  - Floating-point: finite values that overflow the target format after rounding encode as infinity of the same sign. Infinities and `NaN` are preserved.

> **Specification Clarification (Floating-Point Rounding, Overflow Order, and Subnormals — `REPORT.md` Gaps #2 & #3):**
> The upstream specification omits the `float16` rounding mode, `float64`-to-`float32` saturation behavior, `NaN` preservation, and whether truncated float overflow is tested before or after rounding. Conformance analysis establishes the following normative rules:
>
> 1. **Rounding to `float32`:** Round to nearest, ties to even (IEEE 754 default, matching C `(float)double_val`).
> 2. **Rounding to `float16`:** Values wider than `float32` (such as `double`) are first rounded to `float32` (ties to even), then rounded from `float32` to `float16` using **round to nearest, ties away from zero**. All three upstream implementations (`pydronecan`, `libcanard`, `libuavcan`) round `float16` halfway cases away from zero (for example, `1 + 2^-11` encodes as `0x3C01` = `1 + 2^-10`, and `2^-25` encodes as `0x0001` = `2^-24`).
> 3. **Subnormals:** Subnormal `float16`, `float32`, and `float64` values must be preserved on both encoding and decoding; flush-to-zero is non-conforming.
> 4. **Post-rounding overflow check (IEEE 754 semantics):** Overflow occurs only if the *rounded* result exceeds the maximum finite value of the target format. For `float16`, the largest finite value is `65504.0` (`0x7BFF`) and the halfway point to `65536.0` is `65520.0`. Therefore:
>    - `65519.0` rounds down to `65504.0` (`0x7BFF`) in **both** `saturated` and `truncated` modes.
>    - `65520.0` rounds away from zero to `65536.0` (overflow): encodes as `65504.0` (`0x7BFF`) in `saturated` mode and `+inf` (`0x7C00`) in `truncated` mode.
> 5. **Finite overflow in intermediate `float32` conversion:** A finite `double` that overflows `float32` when encoding a `saturated float16` field must saturate to `±65504.0`, not encode as `±inf`.
> 6. **`NaN` and `±inf`:** `NaN` is preserved as quiet `NaN` in both cast modes. `±inf` is preserved as `±inf` in both cast modes.

> **Implementation & Compatibility Note (Cast Mode Deviations in Upstream Libraries):**
> - **`libcanard` + `dronecan_dsdlc`:** Ignores cast mode on integers (`canardEncodeScalar` always masks low bits, affecting 40 standard DSDL types) and omits saturation in `canardConvertNativeFloatToFloat16` (finite values `>= 65520.0` encode as `±inf` even in `saturated` mode).
> - **`pydronecan`:** Clamps `±inf` to `±max` in `saturated` floating-point fields (`cast.sat_f16.inf`, `cast.sat_f16.neg_inf`, `cast.sat_f32.inf`), violating the rule that infinities are preserved.
> - **`pydronecan` and `libuavcan`:** Test truncated `float16` overflow before rounding (`value > 65504.0`), causing `65519.0` to encode as `+inf` instead of `65504.0` (`cast.trunc_f16.65519`).

### 3.5 Naming Rules

- **Mandatory (enforced by compiler):** Field, constant, namespace, and type names must match `[A-Za-z][A-Za-z0-9_]*`.
- **Recommended style:** `snake_case` for fields and namespaces, `UPPER_SNAKE_CASE` for constants, `CamelCase` for data types.
- **Advisory conventions:** Nouns/adjectives for messages (suffix `Command` or `Status` where applicable); verbs for services (prefix `Get` or `Set` where applicable).

### 3.6 Data Type Compatibility and Signatures

Two DSDL definitions are compatible if and only if they have the same full name and identical **data type signatures** (64-bit hashes). Constants are excluded from signature calculation so enumerations can be extended without breaking wire compatibility.

#### Signature Hash Function (CRC-64-WE)

- Polynomial: `0x42F0E1EBA9EA3693`
- Initial value: `0xFFFFFFFFFFFFFFFF`
- Bit reflection: none (MSB-first)
- Final XOR: `0xFFFFFFFFFFFFFFFF`
- Check value for ASCII `"123456789"`: `0x62EC59E3F1A4F00A`

```python
class Signature:
    MASK64 = 0xFFFFFFFFFFFFFFFF
    POLY = 0x42F0E1EBA9EA3693

    def __init__(self, extend_from=None):
        self._crc = ((int(extend_from) & self.MASK64) ^ self.MASK64) if extend_from is not None else self.MASK64

    def add(self, data_bytes):
        for b in data_bytes:
            self._crc ^= (b << 56) & self.MASK64
            for _ in range(8):
                if self._crc & (1 << 63):
                    self._crc = ((self._crc << 1) & self.MASK64) ^ self.POLY
                else:
                    self._crc <<= 1

    def get_value(self):
        return (self._crc & self.MASK64) ^ self.MASK64
```

#### Normalized Data Type Definition

Construct the normalized definition string by applying these transformations:

1. Strip all comments.
2. Remove all constant definitions and any `OVERRIDE_SIGNATURE` directive.
3. Explicitly specify cast mode (`saturated` or `truncated`) on every primitive field, including `bool` (`saturated bool`). Omit cast modes on `voidX` fields and nested compound fields.
4. Rewrite dynamic array bounds `[<X]` to `[<=Y]` where `Y = X - 1`.
5. Replace short names of nested compound types with their full names.
6. Preserve `@union` (if present) on its own line immediately preceding the first field of the message or service part to which it applies.
7. Normalize whitespace: remove blank lines, leading/trailing spaces, and collapse internal separators to single ASCII spaces (`cast_mode type name`, or `type name` for compounds, or `voidX` for voids).
8. Prepend the full data type name on line 1.
9. Join lines with ASCII LF (`0x0A`) with **no trailing newline**.

Example service `root.A`:

```text
root.A
root.B foobar
saturated float16 foo
saturated bool flag
void7
---
truncated uint8 foo
root.ns1.B[<=3] baz
```

#### DSDL Signature and Data Type Signature

1. **DSDL signature:** If `OVERRIDE_SIGNATURE` is present, its 64-bit value is the DSDL signature; otherwise, compute `CRC-64-WE(normalized_definition)`.
2. **Data type signature:**
   - Initialize `sig` to the type's DSDL signature.
   - Traverse all fields in declaration order (for services: all request fields followed by all response fields).
   - For each field whose type is a nested compound structure or an array of nested compound structures, extend `sig` with the nested type's data type signature:
     1. Save `prev = sig`.
     2. Feed the 8 bytes of `nested_sig` in little-endian (LSB-first) order into `CRC-64-WE` initialized from `sig`.
     3. Feed the 8 bytes of `prev` in little-endian (LSB-first) order into the same CRC state.
     4. Set `sig` to the resulting CRC output.
   - Primitive and void fields (and arrays thereof) are skipped. If the same nested type appears in multiple fields, it extends `sig` once per field occurrence.

#### Aggregate Signature

For a set of data types **A**:

1. Sort **A** lexicographically by full data type name in **descending** ASCII order.
2. Initialize `sig` with the data type signature of the first element.
3. Extend `sig` sequentially with the data type signature of each remaining element using the hash extension algorithm above.

### 3.7 Data Type IDs

Standard and vendor DTID ranges are defined in [Section 5.1](#51-id-distribution). Message DTIDs (`0..65535`) and service DTIDs (`0..255`) occupy independent namespaces. Devices must allow end users to reassign DTIDs for vendor-specific types; reassigning a DTID does not alter the data type signature.

### 3.8 Wire Serialization and Deserialization

Serialized payloads are tightly packed bitstreams with no implicit field alignment and no header/footer. The complete serialized bitstream is zero-padded at the end to an integral byte boundary.

#### Scalar Byte Order and Bit Order

Byte order is **little-endian** (LSB first). Bit order within each byte is **MSB first** (bit index 0 is the most significant bit `0x80`).

> **Specification Clarification (Exact Scalar Bit-Packing Procedure):**
> The upstream specification defers the exact bit-packing algorithm to a diagram and "existing implementations." Explicitly, a scalar field of bit length `n` holding value `v` is encoded as follows:
>
> 1. Take the `n` least significant bits of `v` (two's complement for signed integers; IEEE 754 binary pattern for floats).
> 2. Arrange those bits into `ceil(n / 8)` bytes in little-endian order: byte `0` holds bits `0..7`, byte `1` holds bits `8..15`, etc.
> 3. If `n mod 8 != 0`, the final byte holds the remaining `r = n mod 8` most significant bits of `v` in its low bits; left-shift that final byte by `8 - r` bits so those `r` bits occupy its most significant bit positions (`7 .. 8 - r`).
> 4. Append the first `n` bits of this byte array sequentially to the output bitstream, reading each byte from MSB (bit 7) down to LSB (bit 0).
>
> Decoding reverses steps 1–4 (and sign-extends bit `n - 1` for `intX`).
>
> **Worked example (Chapter 3 figure):**
> Fields: `uint12(0xBEDA -> 0xEDA)`, `int3(-1 -> 0b111)`, `int4(-5 -> 0b1011)`, `int2(-1 -> 0b11)`, `uint4(0x88 -> 0x8)`:
> - `0xEDA` (12 bits): bytes `[0xDA, 0xE0]` → bits `11011010 1110`
> - `-1` (3 bits): `111`
> - `-5` (4 bits): `1011`
> - `-1` (2 bits): `11`
> - `0x8` (4 bits): `1000`
> - Concatenated (25 bits) + 7 trailing zero pad bits → `11011010 11101111 01111100 00000000` = **`0xDA 0xEF 0x7C 0x00`**.

#### Fixed-Size Arrays

A static array `T[N]` serializes identically to `N` consecutive fields of type `T` with no length prefix and no inter-element padding.

#### Dynamic Arrays and Tail Array Optimization (TAO)

`T[<X]` and `T[<=X-1]` are identical on the wire (maximum capacity `M = X - 1`). Normally, a dynamic array is preceded by an unsigned length prefix of bit width `ceil(log2(M + 1))`.

Because classic CAN transfers report payload length at 8-bit resolution, the length prefix can be omitted under **Tail Array Optimization (TAO)**.

> **Specification Clarification (Recursive TAO Rules and Minimum Bit Length — `REPORT.md` Gap #1):**
> The upstream specification's prose states that TAO applies only to the last field of the top-level structure, which directly contradicts Chapter 3 Examples `root.X` and `root.Z`, and never defines *minimum bit length* (which must treat dynamic arrays as 0 bits for Examples `root.E` and `root.X` to hold). Furthermore, it omits how `@union` propagates TAO. The exact normative rule matching all Chapter 3 examples and `pydronecan`/`libuavcan` is recursive via a boolean `tao` flag:
>
> 1. **Top-level entry:** On classic CAN (Chapter 4.1), the top-level message or service part begins with `tao = true`. On CAN FD (Chapter 4.4), `tao = false` at every level.
> 2. **Struct:** Passes its `tao` flag to its **last field**; all preceding fields are encoded/decoded with `tao = false`.
> 3. **Union (`@union`):** Emits/reads its `ceil(log2(N))`-bit tag, then passes its `tao` flag to the **selected field**.
> 4. **Static array (`T[K]`):** Passes its `tao` flag to its **last element** (index `K - 1`); elements `0 .. K - 2` use `tao = false`.
> 5. **Dynamic array (`T[<=M]`):**
>    - If `tao == true` **and** `min_bitlen(T) >= 8`: the array is **tail-optimized**. Its length prefix is omitted, and every element is encoded/decoded with `tao = false`. On decode, elements are read until fewer than `min_bitlen(T)` bits (or an incomplete element) remain before the end of the payload.
>    - Otherwise: the `ceil(log2(M + 1))`-bit length prefix is emitted/read. If `len > 0`, elements `0 .. len - 2` use `tao = false` and the **last element** (`len - 1`) receives the array's `tao` flag.
>
> **Definition of `min_bitlen(type)`:**
> - Primitive `bool`, `intX`, `uintX`, `float16/32/64`, or `voidX`: its bit width.
> - Static array `T[K]`: `K * min_bitlen(T)`.
> - Dynamic array `T[<=M]`: **`0`** (regardless of the length prefix bit width).
> - Struct: sum of `min_bitlen(field)` over all fields.
> - Union: `ceil(log2(N)) + min(min_bitlen(field) for field in fields)`.
>
> **Verification against Chapter 3 examples:**
> - `root.A` (`uint8 foo; uint8[<9] array`): `min_bitlen(uint8) = 8 >= 8` → TAO enabled.
> - `root.B` (`float16 foo; uint7[<=8] array`): `min_bitlen(uint7) = 7 < 8` → length prefix kept.
> - `root.C` (`uint8[<=8] array; float16 bar`): `array` is not last → `tao = false`, length prefix kept.
> - `root.D` (`bool[<=42] array`): `min_bitlen(bool) = 1 < 8` → length prefix kept.
> - `root.E` (`root.D[<=42] array`): `min_bitlen(root.D) = 0 < 8` → length prefix kept.
> - `root.Z` (`root.A[<=2] array`): `min_bitlen(root.A) = 8 + 0 = 8 >= 8` → outer `array` is TAO; inner `root.A.array` gets `tao = false` and keeps its 4-bit length prefix.
> - `root.Y` (`root.A[<=2] array; float16 baz`): `array` is not last → no TAO anywhere.
> - `root.Q` (`int4 fooz; float64[<=64] array`): `min_bitlen(float64) = 64 >= 8` → TAO enabled.
> - `root.X` (`root.Q[<=12] array`): `min_bitlen(root.Q) = 4 + 0 = 4 < 8` → outer `array` keeps its 4-bit length prefix and passes `tao = true` to its final `root.Q` element, whose inner `float64[<=64]` array is tail-optimized.

> **Implementation & Compatibility Note (TAO Defects in `dronecan_dsdlc`):**
> - `dronecan_dsdlc` fails to pass `tao = true` to the last element of a non-TAO dynamic array or static array of structures (`spec.X.classic`, `tao.static_tail.classic`). No published standard type in `dronecan/DSDL` currently triggers this pattern, though custom/vendor types can.
> - `dronecan_dsdlc` computes TAO decode loop bounds as `(payload_len * 8) - 7` in unsigned arithmetic, which underflows on a 0-byte payload for types consisting solely of a TAO array of structures (`spec.Z.empty.classic`, empty `uavcan.equipment.actuator.ArrayCommand`, empty `uavcan.equipment.indication.LightsCommand`), causing valid empty transfers to fail decoding.

#### Unions

A tagged union with `N >= 2` fields encodes a `ceil(log2(N))`-bit unsigned tag (0-based declaration index) immediately followed by the selected field. For example, selecting field index `1` (`uint8 b = 7`) in a 3-field union produces `0b01` followed by `0b00000111` plus 6 zero pad bits → `01000001 11000000` (`0x41 0xC0`).

#### Decoding Errors and Receive Policy

> **Specification Clarification (Mandatory Reject vs. Permissive Accept — `REPORT.md` Decode Rules):**
> The upstream specification does not enumerate malformed-payload error conditions. The conformance suite enforces the following rules:
>
> **A decoder MUST reject (return an error / discard) a payload if:**
> 1. The payload ends before all required fields are decoded (truncated fixed fields, truncated length prefix, or fewer bits than required by an explicit dynamic array length).
> 2. A decoded union tag is `>= N` (number of union alternatives).
> 3. A decoded dynamic array length prefix exceeds the DSDL maximum capacity `M`.
> 4. A tail-optimized array decodes more than `M` complete items.
>
> **A decoder MUST accept (not reject) a payload if:**
> 1. Extra trailing bytes remain after the decoded structure ends (both on CAN FD, where DLC quantization adds zero padding, and on classic CAN). Trailing bits and bytes are ignored.
> 2. A tail-optimized array ends with fewer remaining bits than needed for another complete element (a partial trailing element, such as 1 extra byte after decoding `uint16` elements or 1–7 trailing padding bits). Complete elements are retained and the incomplete trailing bits are discarded.
> 3. Void bits or final byte-alignment padding bits are non-zero.
>
> **Encoders MUST reject (refuse to encode):** dynamic arrays with length `> M`, static arrays with length `!= K` (in dynamically-sized language bindings), and unions with tag `>= N`.
>
> **Upstream deviations:** `pydronecan` accepts dynamic arrays longer than `M` (`dec.array_len`, `dec.tao_over_max`) and rejects partial trailing TAO elements (`dec.tao_partial`). `dronecan_dsdlc` rejects trailing bytes on classic CAN (`dec.trailing.*`) and rejects partial trailing TAO elements (`dec.tao_partial`). `libuavcan` and `sfwa-dronecan` conform to all decode rules.

### 3.9 Vendor-Specific Data Types

Vendors must place non-standard definitions in a dedicated root namespace (typically matching the organization name, starting with an ASCII letter). Defining vendor-specific types under `uavcan.*` is strictly prohibited. SI units should be used wherever possible.

---

## 4. Transport Layers

### 4.1 CAN Bus Transport Layer (Classic CAN / bxCAN)

#### 4.1.1 Transfer Types and Properties

A *transfer* is a logical transmission of a serialized DSDL payload:

- **Message transfer:** broadcast (`source_node_id` in `1..127`, `dtid` in `0..65535`).
- **Anonymous message transfer:** broadcast from a passive node (`source_node_id == 0`, `dtid` in `0..3`, **single-frame only**, 14-bit random discriminator).
- **Service request transfer:** unicast client → server (`source_node_id` in `1..127`, `destination_node_id` in `1..127`, `dtid` in `0..255`, `request_not_response == 1`).
- **Service response transfer:** unicast server → client (`source_node_id` in `1..127`, `destination_node_id` in `1..127`, `dtid` in `0..255`, `request_not_response == 0`).

Every transfer carries a 5-bit priority (`0` = highest, `31` = lowest; constant across all frames of a multi-frame transfer) and a 5-bit transfer ID (`0..31`).

**Default timing recommendations:**

- Abort outbound message or service transfer transmission if not completed within **1 s**.
- Service client request timeout: **1 s**.
- Service server processing time budget: **< 0.5 s**.

#### 4.1.2 Transfer ID Computation

For message broadcasts and service requests, a sender maintains a *transfer ID map* keyed by transfer descriptor `(transfer_type, dtid, source_node_id[, destination_node_id])`. A new entry initializes to `0`; each emitted transfer uses the current value and increments it modulo 32. Senders may evict map entries idle for **> 2 seconds**.

For service responses, the transfer ID **must be copied verbatim** from the corresponding service request. Priority should also match the request.

#### 4.1.3 Frame Format (CAN 2.0B, 29-Bit Extended ID)

DroneCAN uses extended 29-bit CAN identifiers exclusively (CAN 2.0A 11-bit frames on the same bus are ignored).

**Message broadcast CAN ID (29 bits, MSB bit 28 down to LSB bit 0):**

| Bits | Width | Field | Allowed values |
| --- | --- | --- | --- |
| `28..24` | 5 | Priority | `0..31` |
| `23..8` | 16 | Message type ID | `0..65535` |
| `7` | 1 | Service not message | `0` |
| `6..0` | 7 | Source node ID | `1..127` |

**Anonymous message CAN ID (29 bits):**

| Bits | Width | Field | Allowed values |
| --- | --- | --- | --- |
| `28..24` | 5 | Priority | `0..31` |
| `23..10` | 14 | Discriminator | Pseudo-random / payload-derived |
| `9..8` | 2 | Lower bits of message type ID | `0..3` |
| `7` | 1 | Service not message | `0` |
| `6..0` | 7 | Source node ID | `0` |

**Service request / response CAN ID (29 bits):**

| Bits | Width | Field | Allowed values |
| --- | --- | --- | --- |
| `28..24` | 5 | Priority | `0..31` |
| `23..16` | 8 | Service type ID | `0..255` |
| `15` | 1 | Request not response | `1` = request, `0` = response |
| `14..8` | 7 | Destination node ID | `1..127` |
| `7` | 1 | Service not message | `1` |
| `6..0` | 7 | Source node ID | `1..127` |

#### 4.1.4 CAN Data Field and Tail Byte

Every DroneCAN CAN frame carries 0 or more data bytes followed by a mandatory **tail byte** as the final byte of the frame (minimum frame length: 1 byte):

| Bit(s) | Mask | Field | Single-frame value | Multi-frame value |
| --- | --- | --- | --- | --- |
| `7` | `0x80` | Start of Transfer (SOT) | `1` | `1` on first frame, `0` otherwise |
| `6` | `0x40` | End of Transfer (EOT) | `1` | `1` on last frame, `0` otherwise |
| `5` | `0x20` | Toggle bit (TOG) | `0` | `0` on first frame, alternating `1, 0, 1, ...` on subsequent frames |
| `4..0` | `0x1F` | Transfer ID (TID) | `0..31` | `0..31` (identical across all frames of the transfer) |

#### 4.1.5 Single-Frame vs. Multi-Frame Decomposition and Transfer CRC

- **Single-frame transfer (classic CAN):** Used when `payload_len <= 7` bytes. Frame data is `payload[0..len-1]` followed by tail byte `(0xC0 | tid)`. No transfer CRC is included.
- **Multi-frame transfer (classic CAN):** Used when `payload_len > 7` bytes.
  - Compute the 16-bit **Transfer CRC** using **CRC-16-CCITT-FALSE** (polynomial `0x1021`, initial value `0xFFFF`, no reflection, final XOR `0x0000`, check value `0x29B1` for `"123456789"`).
  - **CRC input:** The 8-byte data type signature in **little-endian (LSB-first)** byte order, followed immediately by the transfer payload bytes.
  - **Frame layout:** Prepend the 2-byte transfer CRC in **little-endian (LSB-first)** byte order to the transfer payload (`[crc_lo, crc_hi, payload...]`). Emit consecutive 7-byte chunks in full 8-byte frames (7 data bytes + tail byte) until the remaining bytes fit in the final frame (`<= 7` data bytes + tail byte). All frames except the last must be completely filled (8 bytes on classic CAN).

> **Specification Clarification (CRC Byte Order and Maximum Payload Length):**
> - The upstream text depicts signature and CRC byte order only in figures. Both the 64-bit data type signature fed into CRC-16-CCITT-FALSE and the 16-bit CRC placed in bytes `[0..1]` of frame 0 are strictly **little-endian (LSB first)**.
> - A transfer payload must not exceed `ceil(max_bitlen / 8)` bytes plus any transport-layer DLC padding (CAN FD). Receivers must accept payloads up to that limit for every subscribed type and may discard longer transfers.

#### 4.1.6 Anonymous Discriminator and Bus Error Abort

Because anonymous frames all carry `source_node_id == 0`, two passive nodes could collide on the same CAN ID with different payloads (collision probability `> 0.006%` for a 14-bit discriminator). Senders must fill the 14-bit discriminator with random or payload-hashed data (for example, 14 bits of CRC-16-CCITT-FALSE over the payload) and **immediately abort transmission** of all queued/pending anonymous frames upon detecting a CAN bus error, disabling automatic retransmission for anonymous frames to prevent bus deadlock.

> **Specification Clarification (Driver Marking for Anonymous Abort):**
> To satisfy the abort-on-bus-error requirement, the protocol stack must flag outbound anonymous frames when submitting them to the CAN driver, and the driver must support cancelling pending marked frames both in its software TX queue and in CAN controller transmit mailboxes.

#### 4.1.7 Redundant Interfaces

Nodes with redundant CAN interfaces (up to 3) transmit every outgoing transfer simultaneously on all active interfaces, except when payloads are interface-specific (such as `uavcan.protocol.GlobalTimeSync`).

#### 4.1.8 Reception State Machine

Transfer ID forward distance from `a` to `b` (5-bit modulo 32) is `d = (b - a) & 0x1F` (range `0..31`), with half-range `16`.

For each non-anonymous transfer descriptor `(transfer_type, dtid, source_node_id[, destination_node_id])`, a receiver maintains:
- `initialized` (boolean, initially `false`)
- `payload` buffer
- `current_transfer_id` (`0..31`)
- `toggle` (expected next toggle bit, `0` or `1`)
- `this_transfer_timestamp` (arrival timestamp of first frame)
- `iface_index` (redundant configurations only)

Timeout constants:
- `tid_timeout = 2 seconds`
- `iface_switch_delay <= 2 seconds` (redundant configurations only; fixed or adaptive)

**Redundant-interface frame reception procedure:**

```text
tid_timed_out        := (frame.timestamp - this_transfer_timestamp) > tid_timeout
same_iface           := (frame.iface_index == iface_index)
first_frame          := frame.start_of_transfer
non_wrapped_tid      := computeForwardDistance(current_transfer_id, frame.transfer_id) < 16
not_previous_tid     := computeForwardDistance(frame.transfer_id, current_transfer_id) > 1
iface_switch_allowed := (frame.timestamp - this_transfer_timestamp) > iface_switch_delay

need_restart := (!initialized)
             or (tid_timed_out)
             or (same_iface and first_frame and not_previous_tid)
             or (iface_switch_allowed and first_frame and non_wrapped_tid)

if need_restart:
    initialized         := true
    iface_index         := frame.iface_index
    current_transfer_id := frame.transfer_id
    payload.clear()
    toggle              := 0
    if not first_frame:
        current_transfer_id := (current_transfer_id + 1) & 0x1F
        return  // Ignore: start of transfer was missed

if frame.iface_index != iface_index: return
if frame.toggle != toggle: return
if frame.transfer_id != current_transfer_id: return

if first_frame:
    this_transfer_timestamp := frame.timestamp

toggle := !toggle
payload.append(frame.data_without_tail_byte)

if frame.end_of_transfer:
    if not first_frame:
        verify CRC-16-CCITT-FALSE(signature_le || payload[2..]) == le16(payload[0..1])
        if CRC mismatch: discard transfer (still advance state below or reset)
    deliverTransfer(payload)
    current_transfer_id := (current_transfer_id + 1) & 0x1F
    toggle := 0
    payload.clear()
```

For a single (non-redundant) interface, `same_iface` is always true and `iface_switch_allowed` is omitted, simplifying `need_restart` to `(!initialized) or (tid_timed_out) or (first_frame and not_previous_tid)`.

Receiver state is updated strictly on incoming frames; no background cleanup timer is required (though idle states older than `tid_timeout` may be reclaimed).

> **Specification Clarification (Anonymous Reception & Single-Frame Deduplication):**
> - **Anonymous reception:** Anonymous message transfers (`source_node_id == 0`) bypass the per-descriptor receiver state machine and transfer ID deduplication because distinct passive nodes share `source_node_id == 0`. Every valid anonymous frame with `SOT == 1` and `EOT == 1` (and `TOG == 0`) is delivered immediately. Any anonymous frame lacking `SOT == 1` or `EOT == 1` (or having `TOG != 0`) must be discarded.
> - **Single-frame deduplication (`REPORT.md` `rx.duplicate`):** Non-anonymous single-frame transfers **must** go through the receiver state machine so a repeated transfer with the same transfer ID within `tid_timeout` (2 s) is dropped (`not_previous_tid` is false because `forwardDistance(tid, current_tid) == 1`). Both `libcanard` (which delivers single-frame transfers before checking TID state) and `pydronecan` (which tracks no receiver TID state) violate this requirement and deliver duplicate single-frame transfers twice.
> - **Single-frame toggle bit:** A single-frame transfer has `SOT = 1, EOT = 1, TOG = 0`; a frame with `SOT = 1, TOG = 1` fails the `frame.toggle != toggle` check (since `toggle` resets to `0` on `need_restart`) and is dropped.

#### 4.1.9 CAN Controller Driver Requirements

All frames of a multi-frame transfer share an identical CAN ID. CAN controller drivers **must preserve FIFO transmission order for frames with identical CAN IDs** (watch for hardware mailboxes that arbitrate by mailbox index rather than submission order).

---

### 4.2 UDP Bus Transport Layer

DroneCAN frames can be transported over IPv4 UDP multicast:

- **Default multicast IP:** `239.65.82.B`, where `B` is the bus index (`0` for the first bus).
- **Default UDP port:** `57732`.
- **Standard URI:** `mcast:B` (for example, `mcast:0` = `239.65.82.0:57732`).

Each UDP datagram carries exactly one CAN or CAN FD frame, with all multi-byte header fields in little-endian byte order:

| Field | Offset | Size | Description |
| --- | --- | --- | --- |
| Magic | `0` | 2 bytes | Constant `0x2934` |
| CRC | `2` | 2 bytes | CRC-16-CCITT-FALSE (init `0xFFFF`, poly `0x1021`, check `0x29B1`) over bytes `[4..end]` (Flags + Message ID + Data) |
| Flags | `4` | 2 bytes | Bit 0 (`0x0001`): `1` = CAN FD frame, `0` = classic CAN frame. Bits `1..15` reserved (must be `0` on TX, ignored on RX) |
| Message ID | `6` | 4 bytes | Bits `0..28`: 29-bit CAN ID. Bit `31`: Extended Frame Format (EFF) flag (always `1` for DroneCAN). Bits `29..30` must be `0` |
| Data | `10` | `0..64` bytes | CAN frame data field including tail byte (`datagram_len - 10` bytes) |

> **Specification Clarification (UDP Packet Validation and Loopback):**
> The upstream text specifies only the five-line field list without defining CRC parameters, flag bit assignments, EFF bit 31, or discard conditions. Receivers must discard datagrams shorter than 10 bytes, datagrams whose payload exceeds the frame format maximum (8 bytes for classic CAN, 64 bytes for CAN FD), or datagrams with invalid magic or CRC. Because IP multicast loops back transmitted packets to the sender, nodes should filter out their own looped-back packets.

---

### 4.3 MAVLink Bus Transport Layer

DroneCAN frames can be tunneled over MAVLink v2 using `CAN_FRAME` (classic CAN, identical to bxCAN frame bytes) and `CANFD_FRAME` (CAN FD, identical to CAN FD frame bytes) messages.

*(Note: the upstream text contains the typo "`CAN_FRAME` or `CAN_FRAME` or `CANFD_FRAME`"; the two valid message types are `CAN_FRAME` and `CANFD_FRAME`.)*

- **Standard URI:** `mavcan:<mavlink_uri>`.

---

### 4.4 CAN FD Bus Transport Layer

CAN FD operation modifies classic CAN transport in three areas:

1. **Frame payload capacity:** Up to **64 bytes** per frame (63 payload bytes + 1 tail byte) instead of 8 bytes.
2. **TAO disabled:** Tail array optimization is **never** used at any nesting level on CAN FD.
3. **Quantized DLC lengths:** Frame lengths above 8 bytes are quantized by ISO 11898-1 CAN FD DLC encoding:

| DLC | 0..8 | 9 | 10 | 11 | 12 | 13 | 14 | 15 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Frame bytes | `0..8` | `12` | `16` | `20` | `24` | `32` | `48` | `64` |

**Bit rates:** Typical deployments use Bit Rate Switching (BRS) with a 1 Mbit/s nominal arbitration phase and a 1, 2, 4, 5, or 8 Mbit/s data phase.

> **Specification Clarification (CAN FD Padding, CRC Coverage, and Mixed Transfers — `REPORT.md` `tx.fd.*` & `rx.fd.*`):**
> The upstream Chapter 4.4 omits frame padding placement, CRC coverage of padding, and mixed-format transfer handling. The normative rules (matching `libcanard`, `libuavcan`, and `sfwa-dronecan`) are:
>
> 1. **Single-frame vs. multi-frame threshold:** Payloads up to **63 bytes** are sent as a single CAN FD frame (no transfer CRC). Payloads of **64 bytes or more** are sent as multi-frame transfers with the 2-byte little-endian transfer CRC prepended to frame 0 (matching Section 4.1.5). Every frame of a multi-frame CAN FD transfer except the last carries 63 data bytes + 1 tail byte (64 bytes total).
> 2. **Zero padding placement:** When `(frame_data_bytes + 1)` exceeds 8 and is not a valid CAN FD DLC length, zero bytes (`0x00`) are inserted **between the data bytes and the tail byte** to round up to the next valid DLC length. The tail byte is always the **last byte** of the frame (`frame[dlc_len - 1]`).
> 3. **CRC coverage of padding:** For a multi-frame CAN FD transfer, the transfer CRC is computed over `signature_le || payload || last_frame_zero_padding` — that is, over the padded payload bytes actually transmitted across all frames, excluding tail bytes.
> 4. **Receiver handling of padding:** Receivers reassemble frames verbatim (including any zero padding bytes before the tail byte) and pass the reassembled buffer to the decoder with `tao = false`. Because TAO is disabled, the decoder stops at the end of the DSDL structure and ignores trailing padding bytes.
> 5. **Mixed CAN FD / classic CAN transfers:** Senders should use one frame format throughout a transfer. Receivers **must accept** a multi-frame transfer mixing CAN FD and classic CAN frames (as may occur across bridges or mixed buses). If any constituent frame is CAN FD, the transfer is flagged as CAN FD (`tao = false` during decoding if applicable). *(Note: `pydronecan` rejects `rx.fd.mixed` when classic-encoded payloads contain an FD-flagged frame because it unconditionally disables TAO across mixed frames during decoding; at the transport layer, frames must reassemble regardless of per-frame FD flag.)*

---

## 5. Application-Level Conventions

### 5.1 ID Distribution

**Message Type IDs (`0..65535`):**

| Range | Allocation |
| --- | --- |
| `[0, 20000)` | Standard message types |
| `[20000, 21000)` | Vendor-specific message types |
| `[21000, 65536)` | Reserved for future use |

**Service Type IDs (`0..255`):**

| Range | Allocation |
| --- | --- |
| `[0, 100)` | Standard service types |
| `[100, 200)` | Reserved for future use |
| `[200, 256)` | Vendor-specific service types |

#### Existing Vendor Message ID Allocations

To avoid collisions within the `[20000, 21000)` vendor message range, [`dronecan/DSDL#81`](https://github.com/dronecan/DSDL/pull/81) documents existing vendor usage and contiguous block allocations (typically 100 IDs for open-source projects and 20 IDs for companies, anchored to each namespace's earliest allocation):

| Range | Namespace | Owner | Type |
| --- | --- | --- | --- |
| `20000–20019` | `ardupilot.*` | ArduPilot | Project |
| `20020–20039` | `com.volz.*` | Volz | Company |
| `20050–20069` | `com.hobbywing.*` | HobbyWing | Company |
| `20070–20089` | `com.tmotor.*` | T-Motor | Company |
| `20110–20129` | `com.himark.*` | Himark | Company |
| `20200–20219` | `com.hex.*` | Hex | Company |
| `20300–20319` | `com.xacti.*` | Xacti | Company |
| `20720–20799` | `ardupilot.*` | ArduPilot | Project |
| `20800–20899` | `px4.*` | PX4 | Project |
| `20900–20919` | `com.auterion.*` | Auterion | Company |

**Legacy / out-of-block message IDs in use** (predating the block table above and verified against `sfwa/DroneCAN-DSDL`, including `20500` noted in `dronecan/DSDL#81` review):

| IDs in use | Namespace | Types / Notes |
| --- | --- | --- |
| `1033, 1035, 1038, 1039, 1332` | `com.tmotor.*` | `ParamCfg`, `FocCtrl`, `PUSHSCI`, `PUSHCAN`, `ParamGet` (in standard range) |
| `2018, 2019` | `com.himark.*` | `ServoCmd`, `ServoInfo` (in standard range) |
| `20009` | `mppt.*` | `Stream` (overlaps `ardupilot.*` `20000–20019` block) |
| `20013` | `com.hobbywing.*` | `GetEscID` (overlaps `ardupilot.*` `20000–20019` block) |
| `20030–20035` | `dronecan.remoteid.*` | `BasicID`, `Location`, `SelfID`, `System`, `OperatorID`, `ArmStatus` (overlaps `com.volz.*` `20020–20039` block) |
| `20100` | `com.hobbywing.*` | `RawCommand` |
| `20300` | `cuav.*` | `CBAT` (overlaps `com.xacti.*` `20300–20319` block) |
| `20402, 20407, 20554` | `com.xacti.*` | `GimbalAttitudeStatus`, `CopterAttStatus`, `GimbalControlData` |
| `20500` | `ardupilot.*` | `BatteryTag` |
| `21910` | `ardupilot.*` | `Proximity` (in `[21000, 65536)` reserved range) |

#### Existing Vendor Service ID Allocations

In-use service IDs within the `[200, 256)` vendor service range (verified in `sfwa/DroneCAN-DSDL` and noted in `dronecan/DSDL#81` discussion):

| IDs in use | Namespace | Types |
| --- | --- | --- |
| `210–217` | `com.hobbywing.esc.*` | `SetID`, `SetBaud`, `SetLED`, `SetDirection`, `SetReportingFrequency`, `SetThrottleSource`, `SelfTest`, `SetAngle` |
| `240` | `mppt.*` | `OutputEnable` |
| `241–242` | `com.hobbywing.esc.*` | `GetMaintenanceInformation`, `GetMajorConfig` |

**Node IDs (`1..127`):**

- `1..125`: Operational nodes (static or dynamically allocated).
- `126..127`: Reserved for diagnostic/debugging tools; should not be assigned to vehicle nodes.

### 5.2 Coordinate Frames and Rotations

All coordinate systems are right-handed:

- **Body frame:** +X forward, +Y right, +Z down (FRD).
- **Camera frame:** +Z forward, +X right, +Y down.
- **World frame:** North-East-Down (NED).
- **Orientation:** Unit quaternion ordered `[X, Y, Z, W]`.
- **Angular rates:** Fixed-axis roll (about X), pitch (about Y), yaw (about Z).

### 5.3 Matrix and Covariance Representation

Square `N x N` matrices are flattened in row-major order into dynamic arrays using compact conventions:

| Array length | Matrix meaning |
| --- | --- |
| `0` | Zero matrix (for covariance: **unknown covariance**) |
| `1` | Scalar matrix (`c * I`) |
| `N` | Diagonal matrix (`A[i] = M[i,i]`) |
| `N * (N + 1) / 2` | Symmetric matrix (upper triangle in row-major order; e.g., for 3x3: `[M11, M12, M13, M22, M23, M33]`) |
| `N^2` | Full square matrix |

In covariance matrices, `+inf` variance indicates an undefined associated measurement; `NaN` may also mark an undefined value, though avoiding `NaN`/`±inf` is advised where practical.

### 5.4 Engineering Units

All fields use SI units unless suffixed with an explicit unit abbreviation (for example, `battery_capacity_wh` for Watt-hours vs. unsuffixed `voltage` in Volts).

---

## 6. Application-Level Functions

### 6.1 Node Initialization and `NodeStatus` Reporting

No bus-level handshake is required before a node begins transmitting. The **only mandatory application-level function** for every DroneCAN node is periodic broadcasting of `uavcan.protocol.NodeStatus` (message DTID `341`, signature `0x0F0868D0C1A7C6F1`, CRC seed `0xBE5F`). Its DTID (`341 = 0b0101010101`) embeds alternating `0`/`1` bits to assist automatic CAN bit rate detection (CiA 801).

**Wire layout (`uavcan.protocol.NodeStatus`, fixed 7 bytes / 56 bits):**

| Byte / Bit offset | Type | Field | Meaning / Values |
| --- | --- | --- | --- |
| Bits `0..31` (bytes `0..3`) | `uint32` | `uptime_sec` | Seconds since node boot; strictly monotonic while running (a decrease signals a node restart) |
| Bits `32..33` | `uint2` | `health` | `HEALTH_OK = 0`, `HEALTH_WARNING = 1`, `HEALTH_ERROR = 2`, `HEALTH_CRITICAL = 3` |
| Bits `34..36` | `uint3` | `mode` | `MODE_OPERATIONAL = 0`, `MODE_INITIALIZATION = 1`, `MODE_MAINTENANCE = 2`, `MODE_SOFTWARE_UPDATE = 3`, `MODE_OFFLINE = 7` |
| Bits `37..39` | `uint3` | `sub_mode` | Reserved (`0` on TX, ignored on RX) |
| Bits `40..55` (bytes `5..6`) | `uint16` | `vendor_specific_status_code` | Implementation-defined status code |

**Timing constants:**

- `MAX_BROADCASTING_PERIOD_MS = 1000` (minimum 1 Hz transmission while online)
- `MIN_BROADCASTING_PERIOD_MS = 2` (maximum 500 Hz transmission)
- `OFFLINE_TIMEOUT_MS = 3000` (peers treat a node as offline if silent longer than 3 s)

Anonymous nodes (`node_id == 0`) **must not** publish `NodeStatus` because DTID `341` exceeds the 2-bit anonymous DTID range (`0..3`). Upon adopting a valid node ID (`1..127`), a node should publish `NodeStatus` immediately and then at its configured period (`2..1000 ms`, default `1000 ms`).

### 6.2 Node Discovery (`GetNodeInfo` and `GetDataTypeInfo`)

Network participants track active nodes by listening to `uavcan.protocol.NodeStatus` and query detailed metadata via:

- **`uavcan.protocol.GetNodeInfo`** (service DTID `1`, signature `0xEE468A8121C46A9E`): strongly recommended for every node and **mandatory** for any node using dynamic node ID allocation.
  - **Request:** empty (`0` bytes).
  - **Response (all fields byte-aligned, max `377` bytes):**
    1. `NodeStatus status` (7 bytes) — current node status with up-to-date `uptime_sec`.
    2. `SoftwareVersion software_version` (15 bytes):
       - `uint8 major`, `uint8 minor` (`0.0` denotes unknown version).
       - `uint8 optional_field_flags`: bit `0` (`OPTIONAL_FIELD_FLAG_VCS_COMMIT = 1`), bit `1` (`OPTIONAL_FIELD_FLAG_IMAGE_CRC = 2`).
       - `uint32 vcs_commit`: short revision / VCS hash.
       - `uint64 image_crc`: firmware image integrity hash; recommended algorithm is **CRC-64-WE** over the full application image padded to 8 bytes, with the embedded CRC field itself zeroed during computation.
    3. `HardwareVersion hardware_version` (19..274 bytes):
       - `uint8 major`, `uint8 minor` (immutable for device lifetime).
       - `uint8[16] unique_id`: globally unique 128-bit hardware identifier. All-zero is **invalid / undefined**. Nodes using dynamic node ID allocation must report the exact same `unique_id` here and in `uavcan.protocol.dynamic_node_id.Allocation`.
       - `uint8[<=255] certificate_of_authenticity`: optional hardware certificate (`0..255` bytes).
    4. `uint8[<=80] name`: non-empty reversed-DNS ASCII node name (e.g., `org.example.esc`), using only `[a-z0-9._-]`. `software_version`, `hardware_version`, and `name` must remain immutable while the node is running.
  - **Format preservation:** A `GetNodeInfo` responder supporting both classic CAN and CAN FD must encode the response using the incoming request's framing format (`tao = !request.canfd`) so classic requesters and CAN FD requesters both decode the tail `name` array correctly.
- **`uavcan.protocol.GetDataTypeInfo`** (service DTID `2`): queries whether a node implements a given `(kind, id)` or full type `name`, returning `signature`, `id`, `kind`, `flags` (`FLAG_KNOWN`, `FLAG_SUBSCRIBED`, `FLAG_PUBLISHING`, `FLAG_SERVING`), and canonical `name`.

### 6.3 Time Synchronization

Network-wide clock synchronization follows Gergeleit and Streich using `uavcan.protocol.GlobalTimeSync` (message DTID `4`, `truncated uint56 previous_transmission_timestamp_usec`; `MIN_BROADCASTING_PERIOD_MS = 40`, `MAX_BROADCASTING_PERIOD_MS = 1100`, `RECOMMENDED_BROADCASTER_TIMEOUT_MS = 2200`).

- **Master election:** Multiple time-sync masters may coexist; only the master with the **lowest node ID** remains active. Higher-ID masters become passive and synchronize as slaves unless the active master is silent for `> T_timeout` (2200 ms). When a lower-ID master appears, slaves switch to it immediately.
- **Master behavior:** Rate-limited to `dt >= T_min` (`40 ms`). If `dt > T_max` (`1100 ms`), zeroes `previous_tx_timestamp[]` on all interfaces. Broadcasts `GlobalTimeSync` independently per CAN interface using a shared incrementing transfer ID (mod 32), placing that interface's previous hardware TX completion timestamp in `previous_transmission_timestamp_usec` (`0` if unavailable or stale) and clearing it until the TX timestamp callback updates it.
- **Slave behavior:** Operates a two-state machine (`STATE_UPDATE` / `STATE_ADJUST`):
  - On first reception, lower-ID master takeover (`source < master_node_id`), or master silence `> T_timeout`: records `(rx_real_timestamp, rx_monotonic_timestamp, master_node_id, iface_index, transfer_id)` and transitions to `STATE_ADJUST`.
  - On subsequent messages from the locked `(master_node_id, iface_index)` while in `STATE_ADJUST`: reverts to `STATE_UPDATE` if `previous_transmission_timestamp_usec == 0`, `transfer_id != (prev_tid + 1) mod 32`, or `dt > T_max`; otherwise computes `phase_error = previous_rx_real_timestamp - msg.previous_transmission_timestamp_usec`, invokes the implementation-defined clock adjustment, and returns to `STATE_UPDATE`.

### 6.4 Node Configuration and Standard Parameters

Recommended configuration services:

- **`uavcan.protocol.param.GetSet`** (service DTID `11`): read or write a single parameter by `name` (taking precedence when non-empty) or `index`, returning current, default, min, and max values.
- **`uavcan.protocol.param.ExecuteOpcode`** (service DTID `10`): `OPCODE_SAVE = 0` (commit parameters to non-volatile memory) or `OPCODE_ERASE = 1` (reset to factory defaults).
- **`uavcan.protocol.RestartNode`** (service DTID `5`): requests remote reboot; requires `uint40 magic_number == 0xACCE551B1E` and replies `bool ok` before restarting.

Standard parameter naming conventions (prefix `uavcan.`):

| Pattern | Meaning |
| --- | --- |
| `uavcan.dtid-<FullTypeName>` | Configured DTID for a data type |
| `uavcan.pubp-<FullTypeName>` | Publication period in microseconds (`0` = disabled) |
| `uavcan.prio-<FullTypeName>` | Transfer priority (`0..31`) |
| `uavcan.node_id` | Local node ID (`0` = dynamic allocation) |
| `uavcan.bit_rate` | CAN bit rate (`0` = automatic detection) |
| `uavcan.id-<Namespace>-<FieldName>` | Instance ID field mapping (e.g., `uavcan.id-uavcan.equipment.esc-esc_index`) |

### 6.5 File Transfer, Firmware Update, Bootloader Profile, and Diagnostics

#### File Services (`uavcan.protocol.file.*`)

Remote file access uses `uavcan.protocol.file.Path` (`uint8[<=200] path`, UTF-8, forward-slash `'/'` separator only) and `uavcan.protocol.file.Error` (`int16 value`: `OK = 0`, `NOT_FOUND = 2`, `IO_ERROR = 5`, `ACCESS_DENIED = 13`, `IS_DIRECTORY = 21`, `INVALID_VALUE = 22`, `FILE_TOO_LARGE = 27`, `OUT_OF_SPACE = 28`, `NOT_IMPLEMENTED = 38`, `UNKNOWN_ERROR = 32767`):

| Service | DTID | Purpose |
| --- | ---: | --- |
| `uavcan.protocol.file.BeginFirmwareUpdate` | `40` | Initiate remote firmware update on an updatee |
| `uavcan.protocol.file.GetInfo` | `45` | Query entry size and `EntryType` flags (exists, file/directory, readable/writable) |
| `uavcan.protocol.file.GetDirectoryEntryInfo` | `46` | Enumerate directory entries by index |
| `uavcan.protocol.file.Delete` | `47` | Delete a file or empty directory |
| `uavcan.protocol.file.Read` | `48` | Read up to `256` bytes starting at `uint40 offset` |
| `uavcan.protocol.file.Write` | `49` | Write up to `192` bytes starting at `uint40 offset` |

#### Firmware Update Protocol

Firmware update involves an *updater* (initiator), a *file server* (often the updater itself), and an *updatee* (target node/bootloader):

1. **Initiation (`BeginFirmwareUpdate`, DTID `40`):**
   - Request carries `uint8 source_node_id` (`0` means use the updater's own source node ID) and `Path image_file_remote_path`.
   - The updatee responds **immediately**, before beginning flash erase or reboot, with `uint8 error` (`ERROR_OK = 0`, `ERROR_INVALID_MODE = 1`, `ERROR_IN_PROGRESS = 2`, `ERROR_UNKNOWN = 255`) and `uint8[<128] optional_error_message`.
2. **Mode transition & bootloader handoff:**
   - Upon accepting (`ERROR_OK`), the updatee prepares for flashing (typically setting `NodeStatus.mode = MODE_SOFTWARE_UPDATE` and rebooting into the bootloader while passing the node ID, file server ID, and image path across reset, or entering update mode directly if already in the bootloader).
   - If the bootloader starts without a valid node ID (for example, on unprogrammed flash or recovery boot), it performs CAN bit-rate detection and dynamic node ID allocation (Section 6.6) using the device's 128-bit `unique_id`, publishes `NodeStatus` (`MODE_INITIALIZATION` or `MODE_SOFTWARE_UPDATE`), and answers `GetNodeInfo` so the updater can identify the hardware and send `BeginFirmwareUpdate`.
3. **Chunked retrieval (`file.Read`, DTID `48`):**
   - The updatee repeatedly calls `uavcan.protocol.file.Read(offset, path)` against `source_node_id`, advancing `offset += len(data)` on each `error.value == OK` response.
   - **End-of-file rule:** A response with `len(data) == 256` (array capacity) means more data may follow; a response with `len(data) < 256` (including `0`) signals EOF.
   - On non-zero `Error` or request timeout, the updatee retries or aborts without marking the new image valid.
4. **Verification and reboot:**
   - The bootloader verifies the written image (e.g., CRC-64-WE over the 8-byte-padded image with the embedded CRC field zeroed, matching `SoftwareVersion.image_crc`), commits validity metadata, and restarts into the application.

#### Constrained Bootloader Transport Profile (`DC_PROFILE_BOOTLOADER=1`)

Flash-constrained bootloaders (e.g., 4–16 KiB bootloader partitions on Cortex-M0/M0+/M4/M7 MCUs) only need to converse with one peer at a time (dynamic allocator, updater, and file server). The `sfwa/dronecan` bootloader profile (`dc_tiny` + bootloader `dc_bits`) narrows the transport while preserving wire conformance with Chapters 4.1 and 4.4:

- **Zero dynamic allocation and zero libc dependencies:** No `malloc`, no transmit queue RAM, no nibble CRC lookup table, and explicit byte-loop `dc_copy`/`dc_zero` guarded with compiler barriers to prevent synthesized `memcpy`/`memset` calls.
- **Compile-time accept filter:** Incoming frames are matched against a static `dc_accept_table[]` of `(transfer, data_type_id, crc_seed)` entries (typically `Allocation`, `GetNodeInfo`, `BeginFirmwareUpdate`, and `file.Read` response). Frames not in the table, service frames addressed to another node, anonymous service frames (`src == 0`), empty frames (`len == 0`), and frames exceeding `DC_FRAME_MAX` (`8` classic / `64` FD) are dropped.
- **Single-buffer multi-frame reassembly and preemption:** One caller-supplied reassembly buffer (`buffer`, `capacity`) is held at a time. While a multi-frame transfer is active (`active == 1`), start frames from a *different* `(transfer, dtid, source)` key are dropped until the active transfer completes or exceeds `DC_TINY_TIMEOUT_MS` (`2000 ms`, wrap-safe 32-bit unsigned difference), whereas a new start frame from the *same* key restarts reassembly cleanly. Multi-frame start frames must have `len >= 4` (2-byte CRC + at least 1 payload byte + tail byte) and `src != 0`. Capacity overflow on either the first or any continuation frame aborts `active = 0`.
- **Single-slot duplicate suppression:** Upon completing any non-anonymous single-frame or multi-frame transfer, the transport records `(last_key, last_tid, last_time, last_valid = 1)` and drops an identical `(key, tid)` start frame arriving within `DC_TINY_TIMEOUT_MS`. Anonymous transfers (`src == 0`) bypass duplicate tracking so consecutive anonymous frames with equal `(key, tid)` are delivered.
- **Direct synchronous transmission:** `dc_tiny_send` validates transfer kind (`RESPONSE`/`REQUEST`/`MESSAGE`), anonymous constraints (`node_id == 0` requires `MESSAGE`, `length <= cap`, `dtid <= 3`), and service endpoints (`dtid <= 255`, `1 <= dst <= 127`), formats 29-bit CAN IDs (including the 14-bit CRC-16 anonymous discriminator), computes multi-frame CRC-16 (including CAN FD last-frame zero-padding when `DC_FRAME_FD=1`) without hardware division, and emits each frame directly through the caller-supplied `dc_frame_send` hook.

#### Diagnostics, Shell, and Panic

- **`uavcan.protocol.debug.LogMessage`** (DTID `16383`) and **`KeyValue`** (DTID `16370`): structured logging and scalar debug telemetry.
- **`uavcan.protocol.AccessCommandShell`** (service DTID `6`): remote interactive command shell.
- **`uavcan.protocol.Panic`** (message DTID `5`): emergency shutdown broadcast.

### 6.6 Dynamic Node ID Allocation

Dynamic node ID allocation enables plug-and-play nodes to obtain a non-persistent node ID (`1..125`) on every boot using `uavcan.protocol.dynamic_node_id.Allocation` (message DTID `1`, signature `0x0B2A812620A11D40`, CRC seed `0xF258`). Dynamic node IDs must **never** be persisted in the allocatee's NVM; a dynamic node must request an allocation on every startup/reset.

Every allocatee must possess a globally unique, non-zero 128-bit `unique_id` matching `uavcan.protocol.HardwareVersion.unique_id` and must implement `uavcan.protocol.GetNodeInfo`.

Supported allocator topologies: **0** (disabled), **1** (single non-redundant allocator), **3** (Raft cluster tolerating 1 failure), or **5** (Raft cluster tolerating 2 failures). Allocation tables are append-only mappings from `unique_id` to `node_id` (wipeable only as a whole).

**Static/dynamic node coexistence rules:**
1. Dynamic nodes may connect to the bus at any time.
2. A static node may connect safely if the allocator already has its entry in the allocation table.
3. A previously unknown static node may connect only when no dynamic allocation is in progress and the allocator is online to discover it via `NodeStatus` + `GetNodeInfo`.

#### Wire Layout and Timing Constants (`uavcan.protocol.dynamic_node_id.Allocation`)

| Bit / Byte offset | Type | Field | Meaning |
| --- | --- | --- | --- |
| Bits `0..6` | `uint7` | `node_id` | Anonymous TX: preferred node ID (`ANY_NODE_ID = 0` for no preference). Non-anonymous TX: `0` during intermediate follow-ups, allocated ID (`1..125`) in final grant. |
| Bit `7` | `bool` | `first_part_of_unique_id` | `true` in stage-1 anonymous requests; `false` in follow-up requests and all non-anonymous allocator broadcasts (ignored on RX from allocator). |
| Bytes `1..17` (TAO on classic CAN; 5-bit length prefix on CAN FD) | `uint8[<=16]` | `unique_id` | Classic CAN anonymous request: at most `MAX_LENGTH_OF_UNIQUE_ID_IN_REQUEST = 6` bytes (fits in 1 classic frame: `1 + 6 + tail = 8` bytes). CAN FD anonymous request: up to all `16` bytes in a single frame. Non-anonymous allocator broadcast: accumulated prefix (`6` or `12` bytes) or complete `16` bytes. |

| Constant | Value | Normative constraint |
| --- | ---: | --- |
| `MIN_REQUEST_PERIOD_MS` | `600` | Must be `> FOLLOWUP_TIMEOUT_MS` so new requests do not collide with in-flight follow-ups |
| `MAX_REQUEST_PERIOD_MS` | `1000` | Advisory upper bound (`T_request` chosen freshly per transmission) |
| `MIN_FOLLOWUP_DELAY_MS` | `0` | Lower bound of `T_followup` |
| `MAX_FOLLOWUP_DELAY_MS` | `400` | Must be `< FOLLOWUP_TIMEOUT_MS` so follow-ups arrive before allocator timeout |
| `FOLLOWUP_TIMEOUT_MS` | `500` | Allocator clears incomplete `current_unique_id` after 500 ms without a follow-up |
| `MAX_LENGTH_OF_UNIQUE_ID_IN_REQUEST` | `6` | Classic CAN per-request ceiling; does not restrict CAN FD |
| `ANY_NODE_ID` | `0` | Indicates no preferred node ID |

#### Allocatee Protocol (Rules A–E)

- **Rule A (initialization):** Subscribe to `Allocation` and start the Request Timer with a random interval `T_request in [600, 1000] ms`.
- **Rule B (Request Timer expiration):** Restart the Request Timer with a fresh random `T_request`; broadcast an anonymous stage-1 `Allocation` (`node_id = preferred`, `first_part_of_unique_id = true`, `unique_id = local_uid[0..5]` on classic CAN or `local_uid[0..15]` on CAN FD). Anonymous TX must use a 14-bit discriminator (e.g., CRC-16 of payload) and flag frames for bus-error abort to resolve collisions.
- **Rule C (on any `Allocation` message):** On receiving *any* `Allocation` message (anonymous or non-anonymous, matching or not), restart the Request Timer with a fresh random `T_request` and cancel any pending follow-up timer.
- **Rule D (non-anonymous follow-up matching prefix):** If `source_node_id != 0`, `0 < len(msg.unique_id) < 16`, and `local_uid` starts with `msg.unique_id`: schedule a follow-up after random `T_followup in [0, 400] ms` (aborted if any `Allocation` message arrives first per Rule C). When the follow-up fires, restart the Request Timer and broadcast an anonymous next-stage `Allocation` (`node_id = preferred`, `first_part_of_unique_id = false`, `unique_id = local_uid[offset : min(offset + per, 16)]` where `offset = len(msg.unique_id)` and `per = 6` classic / `16` FD). An allocatee should transmit at most one allocation stage per tick so a follow-up and a restarted first stage cannot be reordered on the bus.
- **Rule E (non-anonymous grant):** If `source_node_id != 0`, `len(msg.unique_id) == 16`, `msg.unique_id == local_uid`, and `msg.node_id != 0`: stop the allocation timers, adopt `msg.node_id`, stop processing allocation client exchanges, and begin periodic `NodeStatus` broadcasts immediately.

#### Centralized Allocator Protocol, Free-ID Search, and Passive Discovery

A centralized allocator (always holding a static non-zero node ID) maintains an allocation table of `(node_id, unique_id)` bindings, an occupied-ID bitmap (`1..127`), a partial-query accumulator (`alloc_query_uid[16]`, `alloc_query_len`, `alloc_query_ts_us`), and a passive discovery queue:

1. **Self-registration:** On activation (or lazily once a non-zero local node ID is assigned), the allocator marks its own node ID occupied and checked and records its own non-zero `unique_id` in the allocation table so it never assigns its own ID to a peer.
2. **Peer-allocator deferral and discovery gating:** Receiving a non-anonymous `Allocation` (`source != 0`) resets any in-flight `alloc_query_len = 0` without transmitting. While any newly observed peer is awaiting `GetNodeInfo` discovery, the allocator defers answering anonymous allocation requests so it cannot hand out an ID already occupied by an undiscovered static node.
3. **Query expiration and stage accumulation:**
   - Any partial query older than `FOLLOWUP_TIMEOUT_MS` (`500 ms`) is cleared (`alloc_query_len = 0`), checked both on incoming allocation messages and periodically on tick.
   - Anonymous requests with decode failure, `len(unique_id) == 0`, or `len(unique_id) > max_req` (`6` on classic CAN, `16` on CAN FD) are rejected.
   - A `first_part_of_unique_id == true` request starts a new query (`alloc_query_len = len`). A `first_part_of_unique_id == false` request requires `alloc_query_len > 0` and `alloc_query_len + len <= 16` before appending.
   - While `alloc_query_len < 16`, the allocator broadcasts a non-anonymous follow-up `Allocation(node_id = 0, first_part = false, unique_id = accumulated)`.
4. **Lookup, free-ID selection, and grant:**
   - Once `alloc_query_len == 16`, the allocator first looks up the complete `unique_id` in the allocation table; if found, it returns the existing `node_id` even if no free IDs remain.
   - Otherwise, it selects an unoccupied ID within `[lo, hi]` (standard bounds `[1, 125]`; invalid if `hi > 125` or `lo > hi`):
     - If `preferred == 0` (or `preferred > hi`): search downward `hi .. lo`.
     - If `preferred in [lo, hi]`: search upward `preferred .. hi`, then downward `preferred .. lo`.
     - If `0 < preferred < lo`: search upward `lo .. hi`.
   - If a free ID is found, the allocator records `(allocated, unique_id)`, marks the ID occupied and checked, notifies any persistence callback, broadcasts the non-anonymous grant `Allocation(node_id = allocated, first_part = false, unique_id[16])`, and clears `alloc_query_len = 0`. If no free ID exists, no grant is broadcast.
5. **Passive `NodeStatus` monitoring and `GetNodeInfo` discovery:**
   - On receiving any valid `uavcan.protocol.NodeStatus` from `source in 1..127` (`source != self`): mark `source` occupied; if `source` has not yet been checked and is not already being queried, enqueue `source` for `GetNodeInfo` discovery.
   - Sequentially issue `uavcan.protocol.GetNodeInfo` requests to queued nodes (one in-flight at a time). On valid response, store `(source, unique_id)` in the allocation table and mark `source` checked.
   - On `GetNodeInfo` request timeout, retry at least twice (**3 total attempts**). After exhausting retries, mark `source` checked while keeping its occupied bit set (equivalent to a mock entry with `unique_id = 0`) so its static node ID is never reassigned to a dynamic allocatee. If the transport is configured with `0` pending-request slots, mark newly observed nodes occupied and checked immediately without issuing `GetNodeInfo`.

**Redundant allocators (Raft):** Servers discover peers via `uavcan.protocol.dynamic_node_id.server.Discovery` (DTID `390`), elect a leader via `RequestVote` (DTID `31`), and replicate up to 127 `Entry` log records via `AppendEntries` (DTID `30`). When elected leader, the server ensures its own `(node_id, unique_id)` is present in the log (guaranteeing log index `>= 1`). Only a leader with zero uncommitted log entries may emit follow-up or grant responses (`canPublishFollowupAllocationResponse() == true`), preventing a partitioned minority leader from disrupting active multi-stage classic CAN allocations. On CAN FD, 16-byte single-stage requests eliminate multi-stage partition interleaving.

---

## 7. Standard Data Types

Standard and community DSDL definitions are maintained in the [`sfwa/DroneCAN-DSDL`](https://github.com/sfwa/DroneCAN-DSDL) repository (pinned in this repository to commit `a63c1cb6dc49d3950797f4eb61661f8f9677c0c2`). Summary of namespaces in the pinned tree:

| Root namespace | `.uavcan` files | Scope |
| --- | ---: | --- |
| `uavcan` | 86 | Core protocol, equipment (actuators, air data, ESC, GNSS, power, range sensors, safety, etc.), and navigation types |
| `dronecan` | 15 | DroneCAN-specific extensions (protocol, sensors, remote ID, etc.) |
| `ardupilot` | 14 | ArduPilot equipment, GNSS, indication, and telemetry types |
| `com` | 29 | Vendor definitions (`himark`, `hobbywing`, `tmotor`, `xacti`, etc.; 27 use `OVERRIDE_SIGNATURE`) |
| `mppt` | 2 | MPPT power controller types (`OutputEnable`, `Stream`) |
| `cuav` | 1 | CUAV equipment types |

*(Note: `pydronecan`'s default `load_dsdl()` omits the `mppt` namespace unless explicitly loaded; `sfwa-dronecan` loads `mppt` by default. Existing vendor message and service DTID allocations are catalogued in [Section 5.1](#51-id-distribution).)*

---

## 8. Hardware Design Recommendations

### 8.1 Standard Connectors

| Name | Base connector | Bus power (supply / device) | Max current (supply / device) | Compatibility |
| --- | --- | --- | --- | --- |
| **DroneCAN D-Sub** | DE-9 (9-pin; male on device, female on cable) | 23.0–30.0 V (24 V nom.) / 18.0–30.0 V | 3 A / 500 mA | CiA 303 / CANopen |
| **DroneCAN M8** *(default)* | M8 5-circuit **B-coded** (male on device, female on cable) | 23.0–30.0 V (24 V nom.) / 18.0–30.0 V | 3 A / 500 mA | CiA 103 (incompatible with A-coded M8) |
| **DroneCAN Micro** | JST GH 4-circuit (PCB-mounted) | 5.0–5.5 V / 4.0–5.5 V | 1 A / 500 mA | Dronecode Autopilot Standard |

#### Connector Pinouts

**DroneCAN D-Sub (DE-9):**

| Pin | Function | Notes |
| --- | --- | --- |
| 1 | Reserved | Interconnect 1:1 on dual-connector devices |
| 2 | `CAN_L` | Twisted pair with Pin 7 |
| 3 | `CAN_GND` | Must connect to Pin 6 internally |
| 4 | Reserved | Interconnect 1:1 on dual-connector devices |
| 5 | `CAN_SHLD` | Optional |
| 6 | `GND` | Must connect to Pin 3 internally |
| 7 | `CAN_H` | Twisted pair with Pin 2 |
| 8 | Reserved | Error line (unused; see CiA 303) |
| 9 | `V+` | 24 V nominal bus power |

**DroneCAN M8 (5-pin B-coded):**

| Pin | Function | Notes |
| --- | --- | --- |
| 1 | `V+` | 24 V nominal bus power |
| 2 | `CAN_SHLD` | Optional |
| 3 | `CAN_H` | Twisted pair with Pin 4 |
| 4 | `CAN_L` | Twisted pair with Pin 3 |
| 5 | `GND` | Ground |

**DroneCAN Micro (JST GH 4-pin, #30–#26 AWG twisted pair):**

| Pin | Function | 25-pair color code |
| --- | --- | --- |
| 1 | `V+` (5 V) | White/Blue (pair 1 tip) |
| 2 | `CAN_H` | Orange (pair 2 ring) |
| 3 | `CAN_L` | White/Orange (pair 2 tip) |
| 4 | `GND` | Blue (pair 1 ring) |

### 8.2 Topology, Redundancy, and Power Isolation

- Provide two identical parallel connectors per CAN interface to support daisy-chaining without T-connectors (minimizing stubs and failure points).
- When mixing non-redundant and redundant devices on the same network (up to 3 buses), connect all devices to the primary bus and connect only redundant devices to backup buses. Unused redundant interfaces on a device may be left disconnected.
- Bus-powered devices must include overcurrent protection on each power input and prevent reverse/cross-bus current flow between redundant bus power inputs (e.g., via ideal diodes / OR-ing protection).
- Bus-powering supplies should isolate and shut down a shorted redundant bus without disrupting healthy buses.

### 8.3 Recommended CAN Bus Timing Parameters (ISO 11898-2)

| Bit rate | Valid sample point | Recommended sample point | Max bus length (5 ns/m) | Max stub length |
| --- | --- | --- | --- | --- |
| 1000 kbit/s | 75% – 90% | 87.5% | 40 m | 0.3 m |
| 500 kbit/s | 85% – 90% | 87.5% | 100 m | 0.3 m |
| 250 kbit/s | 85% – 90% | 87.5% | 250 m | 0.3 m |
| 125 kbit/s | 85% – 90% | 87.5% | 500 m | 0.3 m |

Automatic bit rate detection (CiA 801) is facilitated by `NodeStatus` broadcasts (`>= 1 Hz`, alternating bit pattern in CAN ID `341`).

---

## 9. Implementation, Compatibility, and Specification Gap Summary

The conformance suite in [REPORT.md](REPORT.md) exposed four direct omissions/ambiguities in the upstream specification and several behavioral divergences among `pydronecan`, `libcanard` + `dronecan_dsdlc`, and `libuavcan`. This section indexes every resolved gap and cross-library compatibility hazard.

### 9.1 Summary of Upstream Specification Omissions & Clarifications

| # | Topic | Upstream Spec Gap | Adopted Normative Rule | Section |
| --- | --- | --- | --- | --- |
| 1 | TAO & minimum bit length | Top-level-only prose contradicts Examples X/Z; *minimum bit length* is never defined; `@union` TAO propagation omitted | Recursive `tao` flag propagation across structs, unions, static arrays, and non-TAO dynamic arrays; `min_bitlen(dynamic_array) = 0` | [3.8](#dynamic-arrays-and-tail-array-optimization-tao) |
| 2 | `float16` rounding mode | No rounding mode stated for IEEE 754 binary16 conversion | Round-to-nearest, ties away from zero (with `double -> float32` ties-to-even first); preserve subnormals | [3.4](#34-cast-modes-and-floating-point-conversion) |
| 3 | Truncated float overflow order | Unclear whether overflow is checked before or after rounding | Check overflow **after** rounding (IEEE 754 behavior: `65519.0 -> 65504.0`, `65520.0 -> +inf`) | [3.4](#34-cast-modes-and-floating-point-conversion) |
| 4 | `OVERRIDE_SIGNATURE` | Undocumented despite use by 27 types in `dronecan/DSDL` | Replaces base DSDL signature prior to nested-type signature extension; excluded from normalized definition | [3.2](#directives), [3.6](#dsdl-signature-and-data-type-signature) |
| 5 | `bool`, `NaN`, and `float32` casting | `bool` non-zero handling, `NaN` preservation, and `float64 -> float32` saturation unspecified | `bool`: non-zero → `1`; `NaN` and `±inf` preserved in both cast modes; `float64 -> float32` saturates to `±FLT_MAX` | [3.4](#34-cast-modes-and-floating-point-conversion) |
| 6 | Normalized definition & signature traversal | `@union` placement, `saturated bool`, `voidX`, trailing newline, constant grammar (`- 42` typo), and repeated nested field order under-specified | Exact 9-step normalization (no trailing `\n`); constant initializers are literals only; nested types extend signature once per field occurrence, request before response | [3.2](#constant-definitions), [3.6](#normalized-data-type-definition) |
| 7 | Scalar bit packing & decode errors | Bit-packing deferred to diagram/implementations; decode error conditions omitted | Explicit 4-step bit-packing algorithm (`0xDA 0xEF 0x7C 0x00`); reject short payloads, bad union tags, over-max arrays; accept trailing bytes and partial trailing TAO items | [3.8](#scalar-byte-order-and-bit-order), [3.8](#decoding-errors-and-receive-policy) |
| 8 | Transport CRC byte order & payload bound | Signature/CRC endianness shown only in figures; maximum transfer payload bound unstated | Signature and CRC are both little-endian; payload bounded by `ceil(max_bitlen / 8)` + DLC padding | [4.1.5](#415-single-frame-vs-multi-frame-decomposition-and-transfer-crc) |
| 9 | Anonymous RX state & TX abort | Anonymous RX interaction with receiver state unstated; driver abort mechanism unstated | Anonymous transfers bypass receiver state and reject non-single-frame packets; stack flags anonymous TX frames for driver abort-on-error | [4.1.6](#416-anonymous-discriminator-and-bus-error-abort), [4.1.8](#418-reception-state-machine) |
| 10 | CAN FD padding, CRC, & mixed transfers | Padding placement, CRC coverage of padding, and mixed FD/classic transfers omitted | Zero-pad between data and tail byte to next DLC length; multi-frame CRC covers last-frame padding; accept mixed FD/classic transfers | [4.4](#44-can-fd-bus-transport-layer) |
| 11 | UDP header & MAVLink typo | UDP CRC variant, flags, EFF bit 31, and discard rules unspecified; MAVLink has duplicate `CAN_FRAME` typo | CRC-16-CCITT-FALSE, bit 0 = FD, bit 31 = EFF, discard `< 10 B` or bad magic/CRC, drop loopback; MAVLink uses `CAN_FRAME` or `CANFD_FRAME` | [4.2](#42-udp-bus-transport-layer), [4.3](#43-mavlink-bus-transport-layer) |

### 9.2 Cross-Library Compatibility Matrix

Observed deviations from the normative rules above (detailed vector-by-vector in [REPORT.md](REPORT.md)):

| Behavior | `sfwa-dronecan` | `libuavcan` | `libcanard` + `dsdlc` | `pydronecan` | Interoperability Impact |
| --- | --- | --- | --- | --- | --- |
| Saturated integer clamping | Conformant | Conformant | Masks low bits (wraps) | Conformant | Affects 40 standard DSDL types when callers pass out-of-range values |
| Saturated `float16` clamping | Conformant | Conformant | Overflows to `±inf` | Clamps `±inf` to `±65504` | Affects 41 standard DSDL types with `float16` fields |
| Truncated `float16` rounding boundary (`65519.0`) | `65504.0` | `+inf` | `65504.0` | `+inf` | Only affects inputs in `(65504.0, 65520.0)` for `truncated float16` |
| TAO on final element of struct array (`Example X`) | Conformant | Conformant | Omits TAO | Conformant | 0 standard types affected; breaks wire compatibility for custom types matching Example X |
| Empty TAO array of structs (`spec.Z.empty.classic`) | Conformant | Conformant | Rejects (u32 underflow) | Conformant | Affects empty `actuator.ArrayCommand` and `indication.LightsCommand` |
| Dynamic array length > DSDL max | Rejects | Rejects | Rejects | Accepts | `pydronecan` accepts malformed over-length arrays |
| Trailing bytes on classic CAN | Accepts | Accepts | Rejects | Accepts | Strict classic decoders fail if extra zero bytes are present |
| Partial trailing element in TAO array | Drops partial | Drops partial | Rejects whole message | Rejects whole message | Lenient policy retains complete elements |
| Duplicate single-frame transfer within 2 s | Drops | Drops | Delivers twice | Delivers twice | Can trigger duplicate command execution on redundant/retransmitted buses |
| Mixed CAN FD / classic CAN multi-frame transfer | Accepts | Accepts | Accepts | Rejects | Affects bridged classic/FD buses |
| `mppt` standard namespace loaded by default | Yes | N/A | N/A | No | `pydronecan` requires explicit `load_dsdl` for `mppt.*` |
