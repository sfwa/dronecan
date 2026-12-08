cmake_minimum_required(VERSION 3.16)
project(sfwa_dronecan VERSION 0.2.0 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(_dc_default_build_tests OFF)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR AND NOT CMAKE_CROSSCOMPILING)
    set(_dc_default_build_tests ON)
endif()

option(DRONECAN_FRAME_CLASSIC "Enable classic 8-byte CAN 2.0B frame support" ON)
option(DRONECAN_FRAME_FD "Enable CAN FD 64-byte frame support" ON)
option(DRONECAN_FEATURE_VALUES "Enable schema interpreter value-list tier (uses double)" ON)
set(DRONECAN_SCHEMA_INDEX_BYTES "1" CACHE STRING "Schema field descriptor index width in bytes (0, 1, or 2)")
option(DRONECAN_CANARD_MULTI_IFACE "Enable libcanard shim multi-interface bitmask support" ON)
option(DRONECAN_CANARD_DEADLINE "Enable libcanard shim TX deadline support" ON)
option(DRONECAN_CANARD_TAO_OPTION "Enable libcanard shim explicit TAO flag support" ON)
option(DRONECAN_ENABLE_TEST_HOOKS "Expose host-only defensive overflow test hooks in c/core/dc_node.c" OFF)
option(DRONECAN_BUILD_TESTS "Build on-device C11 unit tests" "${_dc_default_build_tests}")

function(dc_apply_warnings target)
    if(NOT MSVC)
        target_compile_options(${target} PRIVATE
            -Wall -Wextra -Wshadow -Wundef
            -ffunction-sections -fdata-sections
        )
    endif()
endfunction()

# Full-profile on-device library (DC_PROFILE_BOOTLOADER=0): bit I/O, float16, schema validator,
# schema interpreter, multi-session transport, built-in services, and libcanard compatibility shim.
add_library(dronecan_core STATIC
    c/core/dc_bits.c
    c/core/dc_float16.c
    c/core/dc_schema.c
    c/core/dc_interp.c
    c/core/dc_node.c
    c/core/dc_services.c
    c/core/dc_canard.c
)
add_library(sfwa::dronecan_core ALIAS dronecan_core)
target_compile_features(dronecan_core PUBLIC c_std_11)
target_include_directories(dronecan_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/c/core>
)
target_compile_definitions(dronecan_core PUBLIC
    DC_PROFILE_BOOTLOADER=0
    DC_FRAME_CLASSIC=$<IF:$<BOOL:${DRONECAN_FRAME_CLASSIC}>,1,0>
    DC_FRAME_FD=$<IF:$<BOOL:${DRONECAN_FRAME_FD}>,1,0>
    DC_FEATURE_WIDE=1
    DC_FEATURE_FLOAT16=1
    DC_FEATURE_UNION=1
    DC_FEATURE_STRUCT_ARRAYS=1
    DC_FEATURE_TAO_OPEN=1
    DC_FEATURE_INTERPRETER=1
    DC_FEATURE_ENCODE=1
    DC_FEATURE_DECODE=1
    DC_FEATURE_VALUES=$<IF:$<BOOL:${DRONECAN_FEATURE_VALUES}>,1,0>
    DC_FEATURE_DYNAMIC=1
    DC_FEATURE_SERVICES=1
    DC_FEATURE_ALLOCATION=1
    DC_FEATURE_ALLOCATOR=1
    DC_FEATURE_CANARD_SHIM=1
    DC_SCHEMA_INDEX_BYTES=${DRONECAN_SCHEMA_INDEX_BYTES}
    CANARD_ENABLE_CANFD=$<IF:$<BOOL:${DRONECAN_FRAME_FD}>,1,0>
    CANARD_MULTI_IFACE=$<IF:$<BOOL:${DRONECAN_CANARD_MULTI_IFACE}>,1,0>
    CANARD_ENABLE_DEADLINE=$<IF:$<BOOL:${DRONECAN_CANARD_DEADLINE}>,1,0>
    CANARD_ENABLE_TAO_OPTION=$<IF:$<BOOL:${DRONECAN_CANARD_TAO_OPTION}>,1,0>
    DC_ENABLE_TEST_HOOKS=$<IF:$<BOOL:${DRONECAN_ENABLE_TEST_HOOKS}>,1,0>
)
set_source_files_properties(c/core/dc_services.c PROPERTIES
    COMPILE_OPTIONS "-I${CMAKE_CURRENT_SOURCE_DIR}/tests/support;-include;${CMAKE_CURRENT_SOURCE_DIR}/tests/support/dc_services_types.h"
)
set_source_files_properties(c/core/dc_canard.c PROPERTIES
    COMPILE_OPTIONS "-include;${CMAKE_CURRENT_SOURCE_DIR}/tests/support/dc_canard_standalone.h"
)
dc_apply_warnings(dronecan_core)

# Bootloader-profile on-device library (DC_PROFILE_BOOTLOADER=1): bitwise CRC-16, zero-libc
# byte copy/zero, and dc_tiny single-buffer transport.
add_library(dronecan_bootloader STATIC
    c/core/dc_bits.c
    c/core/dc_tiny.c
)
add_library(sfwa::dronecan_bootloader ALIAS dronecan_bootloader)
target_compile_features(dronecan_bootloader PUBLIC c_std_11)
target_include_directories(dronecan_bootloader PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/c/core>
)
target_compile_definitions(dronecan_bootloader PUBLIC
    DC_PROFILE_BOOTLOADER=1
    DC_FRAME_CLASSIC=$<IF:$<BOOL:${DRONECAN_FRAME_CLASSIC}>,1,0>
    DC_FRAME_FD=$<IF:$<BOOL:${DRONECAN_FRAME_FD}>,1,0>
    DC_FEATURE_WIDE=1
    DC_FEATURE_FLOAT16=1
    DC_FEATURE_INTERPRETER=0
    DC_FEATURE_SERVICES=0
    DC_FEATURE_CANARD_SHIM=0
)
dc_apply_warnings(dronecan_bootloader)

if(DRONECAN_BUILD_TESTS)
    enable_testing()

    add_library(dronecan_test_support STATIC
        tests/support/dc_services_codecs.c
    )
    target_include_directories(dronecan_test_support PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/tests/support
    )
    target_link_libraries(dronecan_test_support PUBLIC dronecan_core)
    dc_apply_warnings(dronecan_test_support)

    function(dc_add_unit_test exe_name src_file lib_target)
        add_executable(${exe_name} ${src_file})
        target_compile_features(${exe_name} PRIVATE c_std_11)
        target_link_libraries(${exe_name} PRIVATE ${lib_target})
        dc_apply_warnings(${exe_name})
        foreach(_extra IN LISTS ARGN)
            target_link_libraries(${exe_name} PRIVATE ${_extra})
        endforeach()
    endfunction()

    dc_add_unit_test(test_bits_float16 tests/c/test_bits_float16.c dronecan_core)
    dc_add_unit_test(test_schema_interp tests/c/test_schema_interp.c dronecan_core)
    dc_add_unit_test(test_node tests/c/test_node.c dronecan_core)
    dc_add_unit_test(test_services tests/c/test_services.c dronecan_test_support)
    target_include_directories(test_services PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests/support)
    dc_add_unit_test(test_canard tests/c/test_canard.c dronecan_core)
    target_include_directories(test_canard PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests/support)
    dc_add_unit_test(test_bootloader tests/c/test_bootloader.c dronecan_bootloader)

    foreach(_case
        bits_u32_and_u64
        bits_crc16_and_inlines
        float16_encode_decode
    )
        add_test(NAME "${_case}" COMMAND test_bits_float16 "${_case}")
    endforeach()

    foreach(_case
        schema_validation
        schema_accessors
        interp_struct_codec
        interp_values_codec
        interp_robustness_errors
    )
        add_test(NAME "${_case}" COMMAND test_schema_interp "${_case}")
    endforeach()

    foreach(_case
        node_init_and_arena
        node_tx_queue_and_framing
        node_rx_static_and_fd
        node_rx_dynamic_pool
        node_services_and_timeouts
    )
        add_test(NAME "${_case}" COMMAND test_node "${_case}")
    endforeach()

    foreach(_case
        services_status_and_info
        services_allocation_client
        services_allocator_server
        services_allocator_discovery
    )
        add_test(NAME "${_case}" COMMAND test_services "${_case}")
    endforeach()

    foreach(_case
        canard_init_and_id
        canard_tx_and_rx
        canard_scalars_and_helpers
    )
        add_test(NAME "${_case}" COMMAND test_canard "${_case}")
    endforeach()

    foreach(_case
        bootloader_bits_and_crc
        bootloader_tiny_rx_tx
    )
        add_test(NAME "${_case}" COMMAND test_bootloader "${_case}")
    endforeach()

    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_FOUND)
        add_test(
            NAME generated_codecs_suite
            COMMAND "${Python3_EXECUTABLE}"
                "${CMAKE_CURRENT_SOURCE_DIR}/tools/check_generated_mcdc.py"
                --cc "${CMAKE_C_COMPILER}"
                --no-mcdc
        )
    endif()
endif()
