# GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
# This file is part of GNSS-SDR.
#
# SPDX-FileCopyrightText: 2010-2020 C. Fernandez-Prades cfernandez(at)cttc.es
# SPDX-License-Identifier: BSD-3-Clause


set(INPUT_FILTER_GR_BLOCKS_SOURCES
    beamformer.cc
    freq_xlating_fir_filter_dp_ccf.cc
    pulse_blanking_cc.cc
    notch_cc.cc
    notch_lite_cc.cc
)

set(INPUT_FILTER_GR_BLOCKS_HEADERS
    beamformer.h
    freq_xlating_fir_filter_dp_ccf.h
    pulse_blanking_cc.h
    notch_cc.h
    notch_lite_cc.h
)

list(SORT INPUT_FILTER_GR_BLOCKS_HEADERS)
list(SORT INPUT_FILTER_GR_BLOCKS_SOURCES)

if(USE_CMAKE_TARGET_SOURCES)
    add_library(input_filter_gr_blocks STATIC)
    target_sources(input_filter_gr_blocks
        PRIVATE
            ${INPUT_FILTER_GR_BLOCKS_SOURCES}
        PUBLIC
            ${INPUT_FILTER_GR_BLOCKS_HEADERS}
    )
else()
    source_group(Headers FILES ${INPUT_FILTER_GR_BLOCKS_HEADERS})
    add_library(input_filter_gr_blocks
        ${INPUT_FILTER_GR_BLOCKS_SOURCES}
        ${INPUT_FILTER_GR_BLOCKS_HEADERS}
    )
endif()

target_link_libraries(input_filter_gr_blocks
    PUBLIC
        Gnuradio::blocks
        Gnuradio::filter
        Volkgnsssdr::volkgnsssdr
        algorithms_libs
    PRIVATE
        Volk::volk
)

if(ENABLE_GLOG_AND_GFLAGS)
    target_link_libraries(input_filter_gr_blocks PRIVATE Gflags::gflags Glog::glog)
    target_compile_definitions(input_filter_gr_blocks PRIVATE -DUSE_GLOG_AND_GFLAGS=1)
else()
    target_link_libraries(input_filter_gr_blocks PRIVATE absl::log)
endif()

target_include_directories(input_filter_gr_blocks
    PUBLIC
        ${GNSSSDR_SOURCE_DIR}/src/core/interfaces
)

if(GNURADIO_USES_STD_POINTERS)
    target_compile_definitions(input_filter_gr_blocks
        PUBLIC -DGNURADIO_USES_STD_POINTERS=1
    )
endif()

# GNU Radio 3.9 dropped the decimation argument of the FIR filter kernel's
# constructor (freq_xlating_fir_filter_dp_ccf.cc). Same test as
# FindGNURADIO.cmake's for 3.9.
if(GNURADIO_VERSION VERSION_GREATER 3.8.99)
    target_compile_definitions(input_filter_gr_blocks
        PRIVATE -DGR_GREATER_39=1
    )
endif()

if(ENABLE_CLANG_TIDY)
    if(CLANG_TIDY_EXE)
        set_target_properties(input_filter_gr_blocks
            PROPERTIES
                CXX_CLANG_TIDY "${DO_CLANG_TIDY}"
        )
    endif()
endif()

set_property(TARGET input_filter_gr_blocks
    APPEND PROPERTY INTERFACE_INCLUDE_DIRECTORIES
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
