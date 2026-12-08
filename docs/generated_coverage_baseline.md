# sfwa/dronecan — Generated Codec Coverage Baseline (Clang + MC/DC)

- **Compiler:** `Apple clang version 21.0.0 (clang-2100.4.1.1)`
- **Flags:** `-O0 -g -fprofile-instr-generate -fcoverage-mapping -fcoverage-mcdc`
- **Fixture:** `tests/dsdl/qa/` (31 synthetic DSDL types covering all fast-path snippet primitives, cast modes, grouped bit-packs, voids, unions, arrays, TAO combinations, skip workers, views, interpreter wrappers, and `--dsdlc` shim/gather wrappers)
- **Reproduction:** `python3 tools/check_generated_mcdc.py`

| Config | Regions | Functions | Lines | Branches | MC/DC |
| :--- | ---: | ---: | ---: | ---: | ---: |
| `dual` | 1712 / 1712 (100.00%) | 137 / 137 (100.00%) | 2085 / 2085 (100.00%) | 1104 / 1104 (100.00%) | — |
| `classic` | 242 / 242 (100.00%) | 35 / 35 (100.00%) | 331 / 331 (100.00%) | 144 / 144 (100.00%) | — |
| `fd` | 178 / 178 (100.00%) | 20 / 20 (100.00%) | 217 / 217 (100.00%) | 110 / 110 (100.00%) | — |
| `dsdlc_gather` | 93 / 93 (100.00%) | 20 / 20 (100.00%) | 128 / 128 (100.00%) | 46 / 46 (100.00%) | 4 / 4 (100.00%) |
| `dsdlc_shim` | 69 / 69 (100.00%) | 16 / 16 (100.00%) | 111 / 111 (100.00%) | 34 / 34 (100.00%) | — |
| **TOTAL** | **2294 / 2294 (100.00%)** | **228 / 228 (100.00%)** | **2872 / 2872 (100.00%)** | **1438 / 1438 (100.00%)** | **4 / 4 (100.00%)** |
