cmake_minimum_required(VERSION 3.16)
project(mculink VERSION 0.1.0 LANGUAGES C)

option(MCULINK_WERROR "Treat compiler warnings as errors" OFF)
option(MCULINK_BUILD_SOFT_PORT "Build the portable software GPIO port" ON)

set(MCULINK_CORE_SOURCES
    src/core/ml_crc32.c
    src/core/ml_ring.c
    src/core/ml_frame.c
    src/core/ml_link.c
)

set(MCULINK_SOURCES ${MCULINK_CORE_SOURCES})

if(MCULINK_BUILD_SOFT_PORT)
    list(APPEND MCULINK_SOURCES src/ports/soft/ml_port_soft.c)
endif()

add_library(mculink STATIC ${MCULINK_SOURCES})
add_library(mculink::mculink ALIAS mculink)

target_include_directories(mculink
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

target_compile_features(mculink PUBLIC c_std_11)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(mculink PRIVATE -Wall -Wextra -Wpedantic)
    if(MCULINK_WERROR)
        target_compile_options(mculink PRIVATE -Werror)
    endif()
endif()

include(GNUInstallDirs)
install(TARGETS mculink EXPORT mculinkTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT mculinkTargets
    FILE mculinkTargets.cmake
    NAMESPACE mculink::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/mculink
)
