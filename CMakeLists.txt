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
    set(CMAKE_C_FLAGS_RELEASE "-O3 -march=native -DNDEBUG -fno-math-errno")
elseif(MSVC)
    set(CMAKE_C_FLAGS_RELEASE "/O2 /DNDEBUG /fp:precise")
endif()

# "One kernel, four wings": the microkernel lives in core/, the extensions in addons/<wing>/.
# Core sources reach an addon header only through these include paths (never through a hardcoded
# ../addons/ relative include). addons/em and addons/optics only ever see core/pcore_api.h.
set(PCORE_CORE_DIR "${CMAKE_SOURCE_DIR}/core")
set(PCORE_ADDON_DIR "${CMAKE_SOURCE_DIR}/addons")
set(PCORE_WINGS gravity em optics)

include_directories(include)
include_directories(${PCORE_CORE_DIR})
foreach(wing ${PCORE_WINGS})
    include_directories(${PCORE_ADDON_DIR}/${wing})
endforeach()

function(apply_static_mingw target)
    if(MINGW)
        target_link_options(${target} PRIVATE -static-libgcc -Wl,-Bstatic -lwinpthread -Wl,-Bdynamic)
    endif()
endfunction()

# 1. Pure Standalone Physics SDK (pcore_sdk.dll + libpcore_sdk.dll.a + public headers)
#    Core and every wing are statically compiled into one target: zero cross-library overhead,
#    and the wing sources are still only allowed to use the public core API.
file(GLOB PCORE_CORE_SOURCES CONFIGURE_DEPENDS "core/*.c")
file(GLOB PCORE_WING_SOURCES CONFIGURE_DEPENDS "addons/*/*.c")
set(PCORE_SDK_SOURCES ${PCORE_CORE_SOURCES} ${PCORE_WING_SOURCES})
add_library(pcore_sdk SHARED ${PCORE_SDK_SOURCES})
target_include_directories(pcore_sdk PRIVATE ${PCORE_CORE_DIR} ${PCORE_ADDON_DIR}/gravity)
target_compile_definitions(pcore_sdk PRIVATE PCORE_BUILD_DLL)
apply_static_mingw(pcore_sdk)
set_target_properties(pcore_sdk PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/bin"
    ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/bin/sdk/lib"
)
# Ship every public header of the kernel + wings (a host that uses gravity/em/optics needs them)
add_custom_command(TARGET pcore_sdk POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_SOURCE_DIR}/bin/sdk/include"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_SOURCE_DIR}/core/pcore_api.h" "${CMAKE_SOURCE_DIR}/bin/sdk/include/pcore_api.h"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_SOURCE_DIR}/addons/gravity/pcore_gravity_api.h" "${CMAKE_SOURCE_DIR}/bin/sdk/include/pcore_gravity_api.h"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_SOURCE_DIR}/addons/em/pcore_em_api.h" "${CMAKE_SOURCE_DIR}/bin/sdk/include/pcore_em_api.h"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_SOURCE_DIR}/addons/optics/pcore_optics_api.h" "${CMAKE_SOURCE_DIR}/bin/sdk/include/pcore_optics_api.h"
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
                # The demo scene drives the gravity wing through its public header
                target_include_directories(${TARGET_NAME} PRIVATE "${PCORE_ADDON_DIR}")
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
    target_include_directories(upgrade_test PRIVATE include ${PCORE_CORE_DIR} ${PCORE_ADDON_DIR}/gravity)
    target_link_libraries(upgrade_test PRIVATE m)
    # The acceptance thresholds were co-calibrated on IEEE double arithmetic at -O2. The kernel
    # relies on threshold comparisons (> PCORE_EPSILON) and isnan semantics, both of which
    # -ffast-math breaks, so the Release flags deliberately carry -fno-math-errno instead.
    # -std=gnu11 additionally leaves FMA contraction on by default, and measured here that
    # single-ulp reassociation is enough to tip one ULP-sensitive test ("eccentric weight on a
    # plank", 8 iterations) over its threshold.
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
    target_include_directories(surface_field_test PRIVATE include ${PCORE_CORE_DIR} ${PCORE_ADDON_DIR}/gravity)

    # Demo plugin headless smoke: builds every scene, drives the picker, checks the heap ledger
    file(GLOB DEMO_PLUGIN_SOURCES CONFIGURE_DEPENDS "plugins/demo/*.c")
    add_executable(demo_smoke_test tests/pcore_demo_smoke.c ${PCORE_SDK_SOURCES} ${DEMO_PLUGIN_SOURCES})
    target_include_directories(demo_smoke_test PRIVATE include ${PCORE_CORE_DIR} ${PCORE_ADDON_DIR}/gravity
                                                     ${PCORE_ADDON_DIR}/em ${PCORE_ADDON_DIR}/optics
                                                     "${CMAKE_SOURCE_DIR}/plugins/demo")
    target_link_libraries(demo_smoke_test PRIVATE m)
    target_link_options(demo_smoke_test PRIVATE
        -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free)
    target_compile_options(demo_smoke_test PRIVATE -O2 -fno-fast-math -ffp-contract=off)
    set_target_properties(demo_smoke_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build")

    # One-kernel-four-wings acceptance suite (gravity split + em + optics)
    add_executable(wings_test tests/pcore_wings.c ${PCORE_SDK_SOURCES})
    target_include_directories(wings_test PRIVATE include ${PCORE_CORE_DIR} ${PCORE_ADDON_DIR}/gravity)
    target_link_libraries(wings_test PRIVATE m)
    target_link_options(wings_test PRIVATE
        -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free)
    target_compile_options(wings_test PRIVATE -O2 -fno-fast-math -ffp-contract=off)
    set_target_properties(wings_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build")
    target_link_libraries(surface_field_test PRIVATE m)
    target_compile_options(surface_field_test PRIVATE -O2 -fno-fast-math -ffp-contract=off)
    target_link_options(surface_field_test PRIVATE
        -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free)
    set_target_properties(surface_field_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build")

    # Batch TA: per-body SDK controls + contact begin/end events.
    # Both are ledger suites: they assert the new policy/event paths allocate nothing.
    add_executable(body_controls_test tests/pcore_body_controls.c ${PCORE_SDK_SOURCES})
    target_include_directories(body_controls_test PRIVATE include ${PCORE_CORE_DIR} ${PCORE_ADDON_DIR}/gravity)
    target_link_libraries(body_controls_test PRIVATE m)
    target_compile_options(body_controls_test PRIVATE -O2 -fno-fast-math -ffp-contract=off)
    target_link_options(body_controls_test PRIVATE
        -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free)
    set_target_properties(body_controls_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build")

    add_executable(contact_events_test tests/pcore_contact_events.c ${PCORE_SDK_SOURCES})
    target_include_directories(contact_events_test PRIVATE include ${PCORE_CORE_DIR} ${PCORE_ADDON_DIR}/gravity)
    target_link_libraries(contact_events_test PRIVATE m)
    target_compile_options(contact_events_test PRIVATE -O2 -fno-fast-math -ffp-contract=off)
    target_link_options(contact_events_test PRIVATE
        -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free)
    set_target_properties(contact_events_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build")

    # Batch TB: rotation/query sync, compound child orientation, EM host charge, field bridge
    add_executable(rotation_query_test tests/pcore_rotation_query.c ${PCORE_SDK_SOURCES})
    target_include_directories(rotation_query_test PRIVATE include ${PCORE_CORE_DIR} ${PCORE_ADDON_DIR}/gravity
                                                           ${PCORE_ADDON_DIR}/em ${PCORE_ADDON_DIR}/optics)
    target_link_libraries(rotation_query_test PRIVATE m)
    target_compile_options(rotation_query_test PRIVATE -O2 -fno-fast-math -ffp-contract=off)
    target_link_options(rotation_query_test PRIVATE
        -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free)
    set_target_properties(rotation_query_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build")

    # Batch TC: physical boundary fixes (compound contacts, polariser, TIR, gravity floor, drag)
    add_executable(physics_bounds_test tests/pcore_physics_bounds.c ${PCORE_SDK_SOURCES})
    target_include_directories(physics_bounds_test PRIVATE include ${PCORE_CORE_DIR} ${PCORE_ADDON_DIR}/gravity
                                                            ${PCORE_ADDON_DIR}/em ${PCORE_ADDON_DIR}/optics)
    target_link_libraries(physics_bounds_test PRIVATE m)
    target_compile_options(physics_bounds_test PRIVATE -O2 -fno-fast-math -ffp-contract=off)
    set_target_properties(physics_bounds_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build")

    # Batch TB: ball-socket cone/twist limits + PD drive, and the general 6-DOF joint
    add_executable(ball_joint_test tests/pcore_ball_joint.c ${PCORE_SDK_SOURCES})
    target_include_directories(ball_joint_test PRIVATE include ${PCORE_CORE_DIR} ${PCORE_ADDON_DIR}/gravity
                                                            ${PCORE_ADDON_DIR}/em ${PCORE_ADDON_DIR}/optics)
    target_link_libraries(ball_joint_test PRIVATE m)
    target_compile_options(ball_joint_test PRIVATE -O2 -fno-fast-math -ffp-contract=off)
    set_target_properties(ball_joint_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build")

    add_executable(joint_6dof_test tests/pcore_joint_6dof.c ${PCORE_SDK_SOURCES})
    target_include_directories(joint_6dof_test PRIVATE include ${PCORE_CORE_DIR} ${PCORE_ADDON_DIR}/gravity
                                                             ${PCORE_ADDON_DIR}/em ${PCORE_ADDON_DIR}/optics)
    target_link_libraries(joint_6dof_test PRIVATE m)
    target_compile_options(joint_6dof_test PRIVATE -O2 -fno-fast-math -ffp-contract=off)
    set_target_properties(joint_6dof_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build")

    # Batch TC: GJK closest-point / separation distance
    add_executable(distance_test tests/pcore_distance.c ${PCORE_SDK_SOURCES})
    target_include_directories(distance_test PRIVATE include ${PCORE_CORE_DIR} ${PCORE_ADDON_DIR}/gravity
                                                       ${PCORE_ADDON_DIR}/em ${PCORE_ADDON_DIR}/optics)
    target_link_libraries(distance_test PRIVATE m)
    target_compile_options(distance_test PRIVATE -O2 -fno-fast-math -ffp-contract=off)
    set_target_properties(distance_test PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build")

    # Full UBSan trap set: compile each one + run it immediately, any UB exits straight through ud2
    set(PCORE_AUDIT_SUITES
        test_analytical_upgrade
        pcore_surface_field
        pcore_wings
        pcore_demo_smoke
        pcore_shape_probe
        pcore_gjk_sat_fuzz
        pcore_scene_smoke
        pcore_gravity
        pcore_integrator
        pcore_trajectory
        pcore_body_controls
        pcore_contact_events
        pcore_rotation_query
        pcore_physics_bounds)

    add_custom_target(ubsan_check
        COMMAND ${CMAKE_COMMAND} -E make_directory "${CMAKE_SOURCE_DIR}/build/ubsan"
        COMMENT "UBSan trap mode: build and run every audit suite"
        VERBATIM)

    foreach(suite ${PCORE_AUDIT_SUITES})
        # The two ledger suites need --wrap too, otherwise __real_* stays undefined
        set(SUITE_WRAP "")
        if(suite STREQUAL "test_analytical_upgrade" OR suite STREQUAL "pcore_surface_field"
           OR suite STREQUAL "pcore_wings" OR suite STREQUAL "pcore_demo_smoke"
           OR suite STREQUAL "pcore_body_controls" OR suite STREQUAL "pcore_contact_events"
           OR suite STREQUAL "pcore_rotation_query" OR suite STREQUAL "pcore_physics_bounds")
            set(SUITE_WRAP -Wl,--wrap=malloc -Wl,--wrap=calloc -Wl,--wrap=realloc -Wl,--wrap=free)
        endif()
        # pcore_scene_smoke pulls the debug-draw helper out of the pcore plugin, so it needs that path
        set(SUITE_INCLUDES "")
        set(SUITE_EXTRA_SOURCES "")
        # list(APPEND), never string concatenation: a "leading space + path" string gets quoted as a
        # single argument by CMake and gcc then sees " -I/path" instead of an include flag.
        if(suite STREQUAL "pcore_demo_smoke")
            file(GLOB SUITE_EXTRA_SOURCES CONFIGURE_DEPENDS "${CMAKE_SOURCE_DIR}/plugins/demo/*.c")
            list(APPEND SUITE_INCLUDES "-I${CMAKE_SOURCE_DIR}/plugins/demo")
        endif()
        if(suite STREQUAL "pcore_scene_smoke")
            list(APPEND SUITE_INCLUDES "-I${CMAKE_SOURCE_DIR}/plugins/pcore")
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
                    -I${CMAKE_SOURCE_DIR}/include -I${PCORE_CORE_DIR} -I${PCORE_ADDON_DIR}/gravity -I${PCORE_ADDON_DIR}/em -I${PCORE_ADDON_DIR}/optics ${SUITE_INCLUDES}
                    ${CMAKE_SOURCE_DIR}/tests/${suite}.c ${PCORE_SDK_SOURCES} ${SUITE_EXTRA_SOURCES}
                    -ffp-contract=off
                    -lm ${SUITE_WRAP} -o "${CMAKE_SOURCE_DIR}/build/ubsan/${suite}.exe"
            COMMAND "${CMAKE_SOURCE_DIR}/build/ubsan/${suite}.exe" ${SUITE_ARGS}
            COMMENT "UBSan: ${suite}"
            VERBATIM)
    endforeach()

endif()
