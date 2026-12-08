if(CONFIG_SFWA_DRONECAN)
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

    zephyr_library()
    zephyr_include_directories(${CMAKE_CURRENT_LIST_DIR}/../c/core)

    zephyr_library_sources(
        ${CMAKE_CURRENT_LIST_DIR}/../c/core/dc_bits.c
    )
    if(_dc_feature_float16)
        zephyr_library_sources(
            ${CMAKE_CURRENT_LIST_DIR}/../c/core/dc_float16.c
        )
    endif()

    if(CONFIG_SFWA_DRONECAN_PROFILE_BOOTLOADER)
        zephyr_library_sources(
            ${CMAKE_CURRENT_LIST_DIR}/../c/core/dc_tiny.c
        )
        set(_dc_tiny_timeout 2000)
        if(DEFINED CONFIG_SFWA_DRONECAN_TINY_TIMEOUT_MS AND NOT "${CONFIG_SFWA_DRONECAN_TINY_TIMEOUT_MS}" STREQUAL "")
            set(_dc_tiny_timeout "${CONFIG_SFWA_DRONECAN_TINY_TIMEOUT_MS}")
        endif()
        zephyr_compile_definitions(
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
        zephyr_library_sources(
            ${CMAKE_CURRENT_LIST_DIR}/../c/core/dc_node.c
        )
        set(_dc_interp 0)
        if(CONFIG_SFWA_DRONECAN_FEATURE_INTERPRETER)
            set(_dc_interp 1)
            zephyr_library_sources(
                ${CMAKE_CURRENT_LIST_DIR}/../c/core/dc_schema.c
                ${CMAKE_CURRENT_LIST_DIR}/../c/core/dc_interp.c
            )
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
            zephyr_library_sources(
                ${CMAKE_CURRENT_LIST_DIR}/../c/core/dc_canard.c
            )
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

        zephyr_compile_definitions(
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
            zephyr_compile_definitions(
                CANARD_ENABLE_CANFD=${_dc_canard_fd}
                CANARD_MULTI_IFACE=${_dc_canard_multi}
                CANARD_ENABLE_DEADLINE=${_dc_canard_deadline}
                CANARD_ENABLE_TAO_OPTION=${_dc_canard_tao}
                DC_CANARD_BUFFER_SIZE=${_dc_canard_buf}U
            )
        endif()
    endif()
endif()
