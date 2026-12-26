cmake_minimum_required(VERSION 3.15)
project(PhysicsCore C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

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
        endif()
    endif()
endforeach()