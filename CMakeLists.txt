cmake_minimum_required(VERSION 3.16)

if(ESP_PLATFORM)
    if(CMAKE_BUILD_EARLY_EXPANSION)
        idf_component_register(INCLUDE_DIRS "c/core")
        return()
    endif()

    set(_dc_frame_classic 0)
    if(CONFIG_SFWA_DRONECAN_FRAME_CLASSIC)
        set(_dc_frame_classic 1)
    endif()
    set(_dc_frame_fd 0)
    if(CONFIG_SFWA_DRONECAN_FRAME_FD)
        set(_dc_frame_fd 1)
    endif()
    if(NOT _dc_frame_classic AND NOT _dc_frame_fd)
        message(FATAL_ERROR "SFWA DroneCAN requires at least one of CONFIG_SFWA_DRONECAN_FRAME_CLASSIC or CONFIG_SFWA_DRONECAN_FRAME_FD")
    endif()

    set(_dc_feature_wide 0)
    if(CONFIG_SFWA_DRONECAN_FEATURE_WIDE)
        set(_dc_feature_wide 1)
    endif()
    set(_dc_feature_float16 0)
    if(CONFIG_SFWA_DRONECAN_FEATURE_FLOAT16)
        set(_dc_feature_float16 1)
    endif()

    set(_dc_esp_srcs "c/core/dc_bits.c")
    if(_dc_feature_float16)
        list(APPEND _dc_esp_srcs "c/core/dc_float16.c")
    endif()

    if(CONFIG_SFWA_DRONECAN_PROFILE_BOOTLOADER)
        list(APPEND _dc_esp_srcs "c/core/dc_tiny.c")
        set(_dc_tiny_timeout 2000)
        if(DEFINED CONFIG_SFWA_DRONECAN_TINY_TIMEOUT_MS AND NOT "${CONFIG_SFWA_DRONECAN_TINY_TIMEOUT_MS}" STREQUAL "")
            set(_dc_tiny_timeout "${CONFIG_SFWA_DRONECAN_TINY_TIMEOUT_MS}")
        endif()
        set(_dc_esp_defs
            DC_PROFILE_BOOTLOADER=1
            DC_FRAME_CLASSIC=${_dc_frame_classic}
            DC_FRAME_FD=${_dc_frame_fd}
            DC_FEATURE_WIDE=${_dc_feature_wide}
            DC_FEATURE_FLOAT16=${_dc_feature_float16}
            DC_FEATURE_INTERPRETER=0
            DC_FEATURE_VALUES=0
            DC_FEATURE_DYNAMIC=0
            DC_FEATURE_SERVICES=0
            DC_FEATURE_CANARD_SHIM=0
            DC_TINY_TIMEOUT_MS=${_dc_tiny_timeout}U
        )
    else()
        list(APPEND _dc_esp_srcs "c/core/dc_node.c")
        set(_dc_interp 0)
        if(CONFIG_SFWA_DRONECAN_FEATURE_INTERPRETER)
            set(_dc_interp 1)
            list(APPEND _dc_esp_srcs "c/core/dc_schema.c" "c/core/dc_interp.c")
        endif()
        set(_dc_values 0)
        if(CONFIG_SFWA_DRONECAN_FEATURE_VALUES)
            set(_dc_values 1)
        endif()
        set(_dc_encode 0)
        if(CONFIG_SFWA_DRONECAN_FEATURE_ENCODE)
            set(_dc_encode 1)
        endif()
        set(_dc_decode 0)
        if(CONFIG_SFWA_DRONECAN_FEATURE_DECODE)
            set(_dc_decode 1)
        endif()
        set(_dc_union 0)
        if(CONFIG_SFWA_DRONECAN_FEATURE_UNION)
            set(_dc_union 1)
        endif()
        set(_dc_struct_arrays 0)
        if(CONFIG_SFWA_DRONECAN_FEATURE_STRUCT_ARRAYS)
            set(_dc_struct_arrays 1)
        endif()
        set(_dc_tao_open 0)
        if(CONFIG_SFWA_DRONECAN_FEATURE_TAO_OPEN)
            set(_dc_tao_open 1)
        endif()
        set(_dc_dynamic 0)
        if(CONFIG_SFWA_DRONECAN_FEATURE_DYNAMIC)
            set(_dc_dynamic 1)
        endif()
        set(_dc_canard 0)
        if(CONFIG_SFWA_DRONECAN_FEATURE_CANARD_SHIM)
            set(_dc_canard 1)
            set(_dc_dynamic 1)
            list(APPEND _dc_esp_srcs "c/core/dc_canard.c")
        endif()
        set(_dc_schema_idx 0)
        if(DEFINED CONFIG_SFWA_DRONECAN_SCHEMA_INDEX_BYTES AND NOT "${CONFIG_SFWA_DRONECAN_SCHEMA_INDEX_BYTES}" STREQUAL "")
            set(_dc_schema_idx "${CONFIG_SFWA_DRONECAN_SCHEMA_INDEX_BYTES}")
        endif()
        set(_dc_max_depth 16)
        if(DEFINED CONFIG_SFWA_DRONECAN_MAX_DEPTH AND NOT "${CONFIG_SFWA_DRONECAN_MAX_DEPTH}" STREQUAL "")
            set(_dc_max_depth "${CONFIG_SFWA_DRONECAN_MAX_DEPTH}")
        endif()
        set(_dc_max_ifaces 3)
        if(DEFINED CONFIG_SFWA_DRONECAN_MAX_IFACES AND NOT "${CONFIG_SFWA_DRONECAN_MAX_IFACES}" STREQUAL "")
            set(_dc_max_ifaces "${CONFIG_SFWA_DRONECAN_MAX_IFACES}")
        endif()

        set(_dc_esp_defs
            DC_PROFILE_BOOTLOADER=0
            DC_FRAME_CLASSIC=${_dc_frame_classic}
            DC_FRAME_FD=${_dc_frame_fd}
            DC_FEATURE_WIDE=${_dc_feature_wide}
            DC_FEATURE_FLOAT16=${_dc_feature_float16}
            DC_FEATURE_INTERPRETER=${_dc_interp}
            DC_FEATURE_VALUES=${_dc_values}
            DC_FEATURE_ENCODE=${_dc_encode}
            DC_FEATURE_DECODE=${_dc_decode}
            DC_FEATURE_UNION=${_dc_union}
            DC_FEATURE_STRUCT_ARRAYS=${_dc_struct_arrays}
            DC_FEATURE_TAO_OPEN=${_dc_tao_open}
            DC_FEATURE_DYNAMIC=${_dc_dynamic}
            DC_FEATURE_SERVICES=0
            DC_FEATURE_CANARD_SHIM=${_dc_canard}
            DC_SCHEMA_INDEX_BYTES=${_dc_schema_idx}
            DC_MAX_DEPTH=${_dc_max_depth}
            DC_MAX_IFACES=${_dc_max_ifaces}U
            DC_ENABLE_TEST_HOOKS=0
        )

        if(_dc_canard)
            set(_dc_canard_fd 0)
            if(CONFIG_SFWA_DRONECAN_CANARD_CANFD AND _dc_frame_fd)
                set(_dc_canard_fd 1)
            endif()
            set(_dc_canard_multi 0)
            if(CONFIG_SFWA_DRONECAN_CANARD_MULTI_IFACE)
                set(_dc_canard_multi 1)
            endif()
            set(_dc_canard_deadline 0)
            if(CONFIG_SFWA_DRONECAN_CANARD_DEADLINE)
                set(_dc_canard_deadline 1)
            endif()
            set(_dc_canard_tao 0)
            if(CONFIG_SFWA_DRONECAN_CANARD_TAO_OPTION)
                set(_dc_canard_tao 1)
            endif()
            set(_dc_canard_buf 512)
            if(DEFINED CONFIG_SFWA_DRONECAN_CANARD_BUFFER_SIZE AND NOT "${CONFIG_SFWA_DRONECAN_CANARD_BUFFER_SIZE}" STREQUAL "")
                set(_dc_canard_buf "${CONFIG_SFWA_DRONECAN_CANARD_BUFFER_SIZE}")
            endif()
            list(APPEND _dc_esp_defs
                CANARD_ENABLE_CANFD=${_dc_canard_fd}
                CANARD_MULTI_IFACE=${_dc_canard_multi}
                CANARD_ENABLE_DEADLINE=${_dc_canard_deadline}
                CANARD_ENABLE_TAO_OPTION=${_dc_canard_tao}
                DC_CANARD_BUFFER_SIZE=${_dc_canard_buf}U
            )
        endif()
    endif()

    idf_component_register(
        SRCS ${_dc_esp_srcs}
        INCLUDE_DIRS "c/core"
    )
    target_compile_features(${COMPONENT_LIB} PUBLIC c_std_11)
    target_compile_definitions(${COMPONENT_LIB} PUBLIC ${_dc_esp_defs})
    return()
endif()

project(sfwa_dronecan VERSION 0.1.0 LANGUAGES C)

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
set(DRONECAN_UNALIGNED_LE "" CACHE STRING "Unaligned little-endian word access: 1, 0, or empty to detect it from the target")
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
target_include_directories(dronecan_core PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/tests/support>
)
target_compile_definitions(dronecan_core PRIVATE
    DC_STANDALONE_SERVICES=1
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

if(NOT DRONECAN_UNALIGNED_LE STREQUAL "")
    target_compile_definitions(dronecan_core PUBLIC DC_UNALIGNED_LE=${DRONECAN_UNALIGNED_LE})
    target_compile_definitions(dronecan_bootloader PUBLIC DC_UNALIGNED_LE=${DRONECAN_UNALIGNED_LE})
endif()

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
        services_allocator_clock_order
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
