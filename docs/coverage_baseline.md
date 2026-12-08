# sfwa/dronecan — Code Coverage Baseline (Clang + MC/DC)

## Capture Metadata

- **Git commit:** `542b5c0`
- **Test suite:** `unit`
- **Compiler & tools:** `Apple clang version 21.0.0 (clang-2100.4.1.1)` / `Apple LLVM version 21.0.0`
- **Instrumentation flags:** `-O0 -g -fprofile-instr-generate -fcoverage-mapping -fcoverage-mcdc`
- **Counting rules:** `per-instantiation-v2` (version `2`)
- **Template coverage policy:** `per-instantiation` (every template instantiation must independently satisfy statement (region/line), decision/branch, and MC/DC coverage; compile-time-only `constexpr` functions count as uncovered unless called at runtime)
- **Primary config:** `default` — Full on-device feature set (CAN 2.0B + CAN FD, value-list tier, 1-byte schema indices, full libcanard shim, plus bootloader profile)
- **Machine-readable snapshot:** [`docs/coverage_baseline.json`](coverage_baseline.json)

### Reproduction

```sh
sfwa-qa coverage --no-html
sfwa-qa coverage --write-baseline
```

## Summary Table

| File | Regions | Functions | Lines | Branches | MC/DC Conditions |
| :--- | ---: | ---: | ---: | ---: | ---: |
| `c/core/dc_bits.c` | 49 / 49 (100.00%) | 9 / 9 (100.00%) | 102 / 102 (100.00%) | 30 / 30 (100.00%) | — |
| `c/core/dc_canard.c` | 257 / 257 (100.00%) | 28 / 28 (100.00%) | 367 / 367 (100.00%) | 178 / 178 (100.00%) | 34 / 34 (100.00%) |
| `c/core/dc_canard.h` | 29 / 29 (100.00%) | — | — | — | — |
| `c/core/dc_float16.c` | 41 / 41 (100.00%) | 2 / 2 (100.00%) | 64 / 64 (100.00%) | 28 / 28 (100.00%) | — |
| `c/core/dc_internal.h` | 113 / 113 (100.00%) | — | — | — | — |
| `c/core/dc_interp.c` | 600 / 600 (100.00%) | 30 / 30 (100.00%) | 648 / 648 (100.00%) | 396 / 396 (100.00%) | 67 / 67 (100.00%) |
| `c/core/dc_node.c` | 826 / 826 (100.00%) | 54 / 54 (100.00%) | 943 / 943 (100.00%) | 504 / 504 (100.00%) | 115 / 115 (100.00%) |
| `c/core/dc_schema.c` | 282 / 282 (100.00%) | 21 / 21 (100.00%) | 290 / 290 (100.00%) | 198 / 198 (100.00%) | 53 / 53 (100.00%) |
| `c/core/dc_services.c` | 420 / 420 (100.00%) | 33 / 33 (100.00%) | 523 / 523 (100.00%) | 278 / 278 (100.00%) | 59 / 59 (100.00%) |
| `c/core/dc_services.h` | 22 / 22 (100.00%) | — | — | — | — |
| `c/core/dc_tiny.c` | 233 / 233 (100.00%) | 5 / 5 (100.00%) | 245 / 245 (100.00%) | 154 / 154 (100.00%) | 35 / 35 (100.00%) |
| `c/core/dronecan_core.h` | 196 / 196 (100.00%) | 8 / 8 (100.00%) | 21 / 21 (100.00%) | — | — |
| **TOTAL** | **3068 / 3068 (100.00%)** | **190 / 190 (100.00%)** | **3203 / 3203 (100.00%)** | **1766 / 1766 (100.00%)** | **363 / 363 (100.00%)** |

## MC/DC Decision Breakdown (Per Instantiation)

Across `sfwa/dronecan` there are **138** instrumented multi-condition decision instantiation(s) comprising **363** conditions (**138** fully covered, **0** partially covered, **0** at 0%):

| File | Decisions | Fully Covered | Partially Covered | 0% Covered | Conditions Covered |
| :--- | ---: | ---: | ---: | ---: | ---: |
| `c/core/dc_canard.c` | 11 | 11 | 0 | 0 | 34 / 34 (100.00%) |
| `c/core/dc_interp.c` | 26 | 26 | 0 | 0 | 67 / 67 (100.00%) |
| `c/core/dc_node.c` | 41 | 41 | 0 | 0 | 115 / 115 (100.00%) |
| `c/core/dc_schema.c` | 20 | 20 | 0 | 0 | 53 / 53 (100.00%) |
| `c/core/dc_services.c` | 27 | 27 | 0 | 0 | 59 / 59 (100.00%) |
| `c/core/dc_tiny.c` | 13 | 13 | 0 | 0 | 35 / 35 (100.00%) |
| **TOTAL** | **138** | **138** | **0** | **0** | **363 / 363 (100.00%)** |

## Uncovered MC/DC Decisions

**0** decision instantiation(s) have uncovered MC/DC independence pairs (**0** missed conditions).
