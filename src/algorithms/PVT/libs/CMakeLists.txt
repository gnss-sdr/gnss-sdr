# GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
# This file is part of GNSS-SDR.
#
# SPDX-FileCopyrightText: 2010-2020 C. Fernandez-Prades cfernandez(at)cttc.es
# SPDX-License-Identifier: BSD-3-Clause

protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS ${GNSSSDR_SOURCE_DIR}/docs/protobuf/monitor_pvt.proto)
protobuf_generate_cpp(PROTO_SRCS2 PROTO_HDRS2 ${GNSSSDR_SOURCE_DIR}/docs/protobuf/gps_ephemeris.proto)
protobuf_generate_cpp(PROTO_SRCS3 PROTO_HDRS3 ${GNSSSDR_SOURCE_DIR}/docs/protobuf/galileo_ephemeris.proto)
# Do not lint protoc-generated sources (honored by CMake >= 3.27)
set_source_files_properties(${PROTO_SRCS} ${PROTO_SRCS2} ${PROTO_SRCS3}
    PROPERTIES SKIP_LINTING ON
)

set(PVT_LIB_SOURCES
    an_packet_printer.cc
    antex_reader.cc
    coarse_time_navigation.cc
    pvt_solution.cc
    geojson_printer.cc
    gpx_printer.cc
    kml_printer.cc
    nmea_printer.cc
    ntrip_rtcm_client.cc
    rinex_printer.cc
    rtcm_printer.cc
    rtcm.cc
    rtklib_solver.cc
    sbas_rtklib_corrections.cc
    serial_port.cc
    monitor_pvt_udp_sink.cc
    monitor_ephemeris_udp_sink.cc
    has_csv_printer.cc
    has_simple_printer.cc
    geohash.cc
    pvt_kf.cc
    signal_enabled_flags.cc
)

set(PVT_LIB_HEADERS
    an_packet_printer.h
    antex_reader.h
    coarse_time_navigation.h
    pvt_conf.h
    pvt_solution.h
    geojson_printer.h
    galileo_ephemeris_store.h
    gpx_printer.h
    kml_printer.h
    nmea_printer.h
    ntrip_rtcm_client.h
    ntrip_rtk_signals.h
    secure_string.h
    rinex_printer.h
    rtcm_printer.h
    rtcm.h
    rtklib_solver.h
    sbas_rtklib_corrections.h
    serial_port.h
    monitor_pvt_udp_sink.h
    monitor_pvt.h
    serdes_monitor_pvt.h
    serdes_galileo_eph.h
    serdes_gps_eph.h
    monitor_ephemeris_udp_sink.h
    has_csv_printer.h
    has_simple_printer.h
    geohash.h
    pvt_kf.h
    signal_enabled_flags.h
)

list(SORT PVT_LIB_HEADERS)
list(SORT PVT_LIB_SOURCES)

if(USE_CMAKE_TARGET_SOURCES)
    add_library(pvt_libs STATIC)
    target_sources(pvt_libs
        PRIVATE
            ${PROTO_SRCS}
            ${PROTO_SRCS2}
            ${PROTO_SRCS3}
            ${PROTO_HDRS}
            ${PROTO_HDRS2}
            ${PROTO_HDRS3}
            ${PVT_LIB_SOURCES}
        PUBLIC
            ${PVT_LIB_HEADERS}
    )
else()
    source_group(Headers FILES ${PVT_LIB_HEADERS} ${PROTO_HDRS} ${PROTO_HDRS2} ${PROTO_HDRS3})
    add_library(pvt_libs
        ${PVT_LIB_SOURCES}
        ${PROTO_SRCS}
        ${PROTO_SRCS2}
        ${PROTO_SRCS3}
        ${PVT_LIB_HEADERS}
        ${PROTO_HDRS}
        ${PROTO_HDRS2}
        ${PROTO_HDRS3}
    )
endif()

if(CMAKE_ANDROID_ARCH_ABI)
        target_compile_definitions(pvt_libs PUBLIC -DANDROID=1)
endif()

target_link_libraries(pvt_libs
    PUBLIC
        Boost::date_time
        protobuf::libprotobuf
        core_system_parameters
        algorithms_libs_rtklib
    PRIVATE
        algorithms_libs
        gnss_sdr_flags
        Matio::matio
        Threads::Threads
)

if(ENABLE_GLOG_AND_GFLAGS)
    target_link_libraries(pvt_libs PUBLIC Glog::glog)

    target_compile_definitions(pvt_libs PUBLIC -DUSE_GLOG_AND_GFLAGS=1)
else()
    target_link_libraries(pvt_libs PUBLIC absl::log)
endif()

get_filename_component(PROTO_INCLUDE_HEADERS_DIR ${PROTO_HDRS} DIRECTORY)

# for concurrent_queue.h
target_include_directories(pvt_libs
    PUBLIC
        ${GNSSSDR_SOURCE_DIR}/src/core/receiver
        ${GNSSSDR_SOURCE_DIR}/src/core/libs
)

# Do not apply clang-tidy fixes to protobuf generated headers
target_include_directories(pvt_libs
    SYSTEM PUBLIC
        ${PROTO_INCLUDE_HEADERS_DIR}
)

target_compile_definitions(pvt_libs PRIVATE -DGNSS_SDR_VERSION="${VERSION}")

if(USE_BOOST_ASIO_IO_CONTEXT)
    target_compile_definitions(pvt_libs
        PUBLIC
            -DUSE_BOOST_ASIO_IO_CONTEXT=1
    )
endif()

# Fix for Boost Asio < 1.70
if(${CMAKE_SYSTEM_NAME} MATCHES "Darwin")
    if((CMAKE_CXX_COMPILER_ID MATCHES "Clang") AND (Boost_VERSION_STRING VERSION_LESS 1.70.0))
        if(${has_string_view})
            target_compile_definitions(pvt_libs
                PUBLIC
                    -DBOOST_ASIO_HAS_STD_STRING_VIEW=1
            )
        else()
            target_compile_definitions(pvt_libs
                PUBLIC
                    -DBOOST_ASIO_HAS_STD_STRING_VIEW=0
            )
        endif()
    endif()
endif()

# Fixes for Boost Asio > 1.86. address::from_string was deprecated in Boost 1.71
if(Boost_VERSION_STRING VERSION_LESS 1.71.0)
    target_compile_definitions(pvt_libs
        PRIVATE
            -DBOOST_ASIO_USE_FROM_STRING=1
    )
    # resolver::iterator retired in Boost 1.87.0, alternative available since 1.71
    # boost::asio::io_context::post deprecated in 1.84 in favor of boost::asio::post
    target_compile_definitions(pvt_libs
        PUBLIC
            -DBOOST_ASIO_USE_RESOLVER_ITERATOR=1
            -DBOOST_ASIO_USE_IOCONTEXT_POST=1
    )
endif()

if((CMAKE_CXX_STANDARD AND CMAKE_CXX_STANDARD VERSION_LESS 17) OR
  (CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS "8.0") OR
  (CMAKE_CXX_COMPILER_ID STREQUAL "Clang" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS "4.0") OR
  (CMAKE_CXX_COMPILER_ID STREQUAL "AppleClang" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS "10.0"))
    target_compile_definitions(pvt_libs
        PUBLIC
            -DNO_FOLD_EXPRESSIONS=1
    )
endif()

set_property(TARGET pvt_libs APPEND PROPERTY INTERFACE_INCLUDE_DIRECTORIES
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
)
