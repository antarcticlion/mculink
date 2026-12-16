cmake_minimum_required(VERSION 3.16)
project(mculink VERSION 0.1.0 LANGUAGES C)

option(MCULINK_WERROR "Treat compiler warnings as errors" OFF)
option(MCULINK_BUILD_SOFT_PORT "Build the portable software GPIO port" ON)
option(MCULINK_RP2_PORT "Build the RP2040/RP2350 port (requires Pico SDK targets)" OFF)
option(MCULINK_LUCKFOX_PORT "Build the Luckfox/Linux spidev port" OFF)

set(MCULINK_CORE_SOURCES
    src/core/ml_crc32.c
    src/core/ml_ring.c
    src/core/ml_frame.c
    src/core/ml_link.c
    src/ports/ag32/ml_port_ag32.c
    src/ports/spi_reg/ml_port_spi_reg.c
    src/ports/cvitek/ml_port_cvitek.c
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

if(MCULINK_LUCKFOX_PORT)
    find_package(Threads REQUIRED)
    add_library(mculink_luckfox STATIC
        src/ports/luckfox/ml_port_luckfox.c
    )
    add_library(mculink::luckfox ALIAS mculink_luckfox)
    target_link_libraries(mculink_luckfox PUBLIC mculink Threads::Threads)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        set(MCULINK_LUCKFOX_WARNINGS -Wall -Wextra -Wpedantic)
        if(MCULINK_WERROR)
            list(APPEND MCULINK_LUCKFOX_WARNINGS -Werror)
        endif()
        set_source_files_properties(
            src/ports/luckfox/ml_port_luckfox.c
            PROPERTIES COMPILE_OPTIONS "${MCULINK_LUCKFOX_WARNINGS}"
        )
    endif()
endif()

if(MCULINK_RP2_PORT)
    add_library(mculink_rp2 STATIC
        src/ports/rp2/ml_port_rp2_pio.c
        src/ports/rp2/ml_port_rp2_native.c
    )
    add_library(mculink::rp2 ALIAS mculink_rp2)
    target_link_libraries(mculink_rp2 PUBLIC
        mculink
        pico_stdlib hardware_pio hardware_spi hardware_dma hardware_gpio
        hardware_clocks
    )
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        set(MCULINK_RP2_WARNINGS -Wall -Wextra -Wpedantic)
        if(MCULINK_WERROR)
            list(APPEND MCULINK_RP2_WARNINGS -Werror)
        endif()
        set_source_files_properties(
            src/ports/rp2/ml_port_rp2_pio.c
            src/ports/rp2/ml_port_rp2_native.c
            PROPERTIES COMPILE_OPTIONS "${MCULINK_RP2_WARNINGS}"
        )
    endif()
endif()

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
