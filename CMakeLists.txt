cmake_minimum_required(VERSION 3.15)
project(PhysicsCore C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# pcore_platform.c uses clock_gettime(CLOCK_MONOTONIC) off Windows; under strict
# -std=c11 the declaration only shows up with POSIX.1-1993 declared (else it falls back to timespec_get).
if(NOT WIN32)
    add_compile_definitions(_POSIX_C_SOURCE=199309L)
endif()

set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
if(MINGW OR CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    set(CMAKE_C_FLAGS_RELEASE "-O3 -march=native -DNDEBUG -ffast-math")
elseif(MSVC)
    set(CMAKE_C_FLAGS_RELEASE "/O2 /DNDEBUG /fp:fast")
endif()

include_directories(include)

function(apply_static_mingw target)
    if(MINGW)
        target_link_options(${target} PRIVATE -static-libgcc -Wl,-Bstatic -lwinpthread -Wl,-Bdynamic)
    endif()
endfunction()

# 1. Pure Standalone Physics SDK (pcore_sdk.dll + libpcore_sdk.dll.a + pcore_api.h)
file(GLOB PCORE_SDK_SOURCES CONFIGURE_DEPENDS "sdk/pcore/*.c")
add_library(pcore_sdk SHARED ${PCORE_SDK_SOURCES})
target_include_directories(pcore_sdk PRIVATE "sdk/pcore")
target_compile_definitions(pcore_sdk PRIVATE PCORE_BUILD_DLL)
apply_static_mingw(pcore_sdk)
set_target_properties(pcore_sdk PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/bin"
    ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/bin/sdk/lib"
)
add_custom_command(TARGET pcore_sdk POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_SOURCE_DIR}/bin/sdk/include"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_SOURCE_DIR}/include/pcore_api.h" "${CMAKE_SOURCE_DIR}/bin/sdk/include/pcore_api.h"
)

# 2. Bootloader executable
file(GLOB BASE_SOURCES CONFIGURE_DEPENDS "base/*.c")
add_executable(base ${BASE_SOURCES})
apply_static_mingw(base)
set_target_properties(base PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/bin")

set(PLUGIN_DIR "${CMAKE_SOURCE_DIR}/bin/plugins")

# 3. Auto-discover and build every subfolder under plugins/ as <folder_name>.dll
file(GLOB PLUGIN_SUBDIRS RELATIVE "${CMAKE_SOURCE_DIR}/plugins" "${CMAKE_SOURCE_DIR}/plugins/*")

foreach(PLUGIN_NAME ${PLUGIN_SUBDIRS})
    set(CURRENT_PLUGIN_PATH "${CMAKE_SOURCE_DIR}/plugins/${PLUGIN_NAME}")
    if(IS_DIRECTORY "${CURRENT_PLUGIN_PATH}")
        file(GLOB PLUGIN_SOURCES CONFIGURE_DEPENDS "${CURRENT_PLUGIN_PATH}/*.c")
        if(PLUGIN_SOURCES)
            set(TARGET_NAME "plugin_${PLUGIN_NAME}")
            add_library(${TARGET_NAME} SHARED ${PLUGIN_SOURCES})
            target_include_directories(${TARGET_NAME} PRIVATE "${CURRENT_PLUGIN_PATH}")
            apply_static_mingw(${TARGET_NAME})
            set_target_properties(${TARGET_NAME} PROPERTIES
                PREFIX ""
                OUTPUT_NAME "${PLUGIN_NAME}"
                RUNTIME_OUTPUT_DIRECTORY "${PLUGIN_DIR}"
            )
            if(PLUGIN_NAME STREQUAL "renderer")
                target_link_libraries(${TARGET_NAME} PRIVATE opengl32 glu32 gdi32 user32)
            endif()
            if(PLUGIN_NAME STREQUAL "pcore" OR PLUGIN_NAME STREQUAL "demo")
                target_compile_definitions(${TARGET_NAME} PRIVATE PCORE_USE_DLL)
                target_link_libraries(${TARGET_NAME} PRIVATE pcore_sdk)
            endif()
            # The wireframe edge-table builder (pcore_debug_draw.c) moved into plugins/pcore/ as a plugin-internal helper,
            # it is no longer compiled into the pcore core library, so no extra kernel include path is needed here.
        endif()
    endif()
endforeach()
# ---------------------------------------------------------------------------
# 4. Audit targets (GNU toolchain only: --wrap is an ld feature,
#    and UBSan here uses GCC's runtime-free trap mode)
# ---------------------------------------------------------------------------
if(CMAKE_C_COMPILER_ID STREQUAL "GNU")

    # The UBSan targets call the compiler directly, so platform macros must be supplied by hand
    set(PCORE_POSIX_DEFINE "")
    if(NOT WIN32)
        set(PCORE_POSIX_DEFINE "-D_POSIX_C_SOURCE=199309L")
    endif()

    # Memory-ledger acceptance suite: compile the SDK sources straight into the executable,
    # that is the only way --wrap intercepts the SDK's own malloc/free (linking the DLL misses them)
    add_executable(upgrade_test tests/test_analytical_upgrade.c ${PCORE_SDK_SOURCES})
    target_include_directories(upgrade_test PRIVATE include sdk/pcore)
    target_link_libraries(upgrade_test PRIVATE m)
    # The acceptance thresholds were co-calibrated on IEEE double arithmetic at -O2. The shipping
    # Release flags carry -ffast-math (deliberate for the SDK); -std=gnu11 additionally leaves FMA
    # contraction on by default, and measured here that single-ulp reassociation is enough to tip
    # one ULP-sensitive test ("eccentric weight on a plank", 8 iterations) over its threshold.
    # Audits therefore run in the calibrated configuration: no fast-math, no contraction.
    target_compile_options(upgrade_test PRIVATE -O2 -fno-fast-math -ffp-contract=off)
    target_link_options(upgrade_test PRIVATE
        -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free)
    set_target_properties(upgrade_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build")

    # Extension acceptance suite (analytic surface + custom force fields + state interface).
    # Same --wrap ledger: it asserts that the whole hot path (surface collision, force fields,
    # 20k ray queries) allocates nothing at all.
    add_executable(surface_field_test tests/pcore_surface_field.c ${PCORE_SDK_SOURCES})
    target_include_directories(surface_field_test PRIVATE include sdk/pcore)
    target_link_libraries(surface_field_test PRIVATE m)
    target_compile_options(surface_field_test PRIVATE -O2 -fno-fast-math -ffp-contract=off)
    target_link_options(surface_field_test PRIVATE
        -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free)
    set_target_properties(surface_field_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build")

    # Full UBSan trap set: compile each one + run it immediately, any UB exits straight through ud2
    set(PCORE_AUDIT_SUITES
        test_analytical_upgrade
        pcore_surface_field
        pcore_shape_probe
        pcore_gjk_sat_fuzz
        pcore_scene_smoke
        pcore_gravity
        pcore_integrator
        pcore_trajectory)

    add_custom_target(ubsan_check
        COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_SOURCE_DIR}/build/ubsan"
        COMMENT "UBSan trap mode: build and run every audit suite"
        VERBATIM)

    foreach(suite ${PCORE_AUDIT_SUITES})
        # The two ledger suites need --wrap too, otherwise __real_* stays undefined
        set(SUITE_WRAP "")
        if(suite STREQUAL "test_analytical_upgrade" OR suite STREQUAL "pcore_surface_field")
            set(SUITE_WRAP -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free)
        endif()
        # pcore_scene_smoke pulls the debug-draw helper out of the pcore plugin, so it needs that path
        set(SUITE_INCLUDES "")
        set(SUITE_EXTRA_SOURCES "")
        if(suite STREQUAL "pcore_scene_smoke")
            set(SUITE_INCLUDES "-I${CMAKE_SOURCE_DIR}/plugins/pcore")
            set(SUITE_EXTRA_SOURCES ${CMAKE_SOURCE_DIR}/plugins/pcore/pcore_debug_draw.c)
        endif()
        # pcore_trajectory is the zero-drift ruler: run it against the checked-in baseline
        set(SUITE_ARGS "")
        if(suite STREQUAL "pcore_trajectory")
            set(SUITE_ARGS --check ${CMAKE_SOURCE_DIR}/tests/baselines/trajectory_baseline.txt)
        endif()
        add_custom_command(TARGET ubsan_check POST_BUILD
            COMMAND ${CMAKE_C_COMPILER}
                    -O1 -g -std=c11 -fsanitize=undefined
                    -fsanitize-undefined-trap-on-error -fno-omit-frame-pointer
                    ${PCORE_POSIX_DEFINE}
                    -I${CMAKE_SOURCE_DIR}/include -I${CMAKE_SOURCE_DIR}/sdk/pcore ${SUITE_INCLUDES}
                    ${CMAKE_SOURCE_DIR}/tests/${suite}.c ${PCORE_SDK_SOURCES} ${SUITE_EXTRA_SOURCES}
                    -lm ${SUITE_WRAP} -o "${CMAKE_SOURCE_DIR}/build/ubsan/${suite}.exe"
            COMMAND "${CMAKE_SOURCE_DIR}/build/ubsan/${suite}.exe" ${SUITE_ARGS}
            COMMENT "UBSan: ${suite}"
            VERBATIM)
    endforeach()

endif()
