# GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
# This file is part of GNSS-SDR.
#
# SPDX-FileCopyrightText: 2026 C. Fernandez-Prades cfernandez(at)cttc.es
# SPDX-License-Identifier: BSD-3-Clause

# Lists of the asn1c runtime and of the generated ULP and LPP codecs
include(${CMAKE_CURRENT_SOURCE_DIR}/asn_sources.cmake)

set(SUPL_LPP_SOURCES
    lpp_agnss_mapper.cc
    lpp_agnss_request.cc
    supl_lpp_codec.cc
    supl_lpp_session.cc
    supl_lpp_transport.cc
)

set(SUPL_LPP_PUBLIC_HEADERS
    lpp_agnss_mapper.h
    lpp_agnss_request.h
    supl_lpp_session.h
    supl_lpp_transport.h
)

set(SUPL_LPP_PRIVATE_HEADERS
    supl_lpp_codec.h
)

set(SUPL_LPP_ASN_SOURCES
    ${SUPL_LPP_ASN_RUNTIME_SOURCES}
    ${SUPL_LPP_ASN_LPP_SOURCES}
    ${SUPL_LPP_ASN_ULP2_SOURCES}
)

set(SUPL_LPP_ASN_HEADERS
    ${SUPL_LPP_ASN_RUNTIME_HEADERS}
    ${SUPL_LPP_ASN_LPP_HEADERS}
    ${SUPL_LPP_ASN_ULP2_HEADERS}
)

if(USE_CMAKE_TARGET_SOURCES)
    add_library(core_libs_supl_lpp STATIC)
    target_sources(core_libs_supl_lpp
        PRIVATE
            ${SUPL_LPP_SOURCES}
            ${SUPL_LPP_PRIVATE_HEADERS}
            ${SUPL_LPP_ASN_SOURCES}
            ${SUPL_LPP_ASN_HEADERS}
        PUBLIC
            ${SUPL_LPP_PUBLIC_HEADERS}
    )
else()
    source_group(Headers
        FILES
            ${SUPL_LPP_PUBLIC_HEADERS}
            ${SUPL_LPP_PRIVATE_HEADERS}
    )
    add_library(core_libs_supl_lpp
        STATIC
            ${SUPL_LPP_SOURCES}
            ${SUPL_LPP_PUBLIC_HEADERS}
            ${SUPL_LPP_PRIVATE_HEADERS}
            ${SUPL_LPP_ASN_SOURCES}
    )
endif()

set_target_properties(core_libs_supl_lpp
    PROPERTIES
        POSITION_INDEPENDENT_CODE ON
)

# The protocol types stay inside this library
target_include_directories(core_libs_supl_lpp
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/asn-runtime
        ${CMAKE_CURRENT_SOURCE_DIR}/asn-lpp
        ${CMAKE_CURRENT_SOURCE_DIR}/asn-ulp2
)

# The TLS client of the RTKLIB streams is reused for the SUPL connection
target_link_libraries(core_libs_supl_lpp
    PUBLIC
        core_system_parameters
    PRIVATE
        algorithms_libs_rtklib
)

if(ENABLE_GLOG_AND_GFLAGS)
    target_link_libraries(core_libs_supl_lpp PRIVATE Gflags::gflags Glog::glog)
    target_compile_definitions(core_libs_supl_lpp PRIVATE -DUSE_GLOG_AND_GFLAGS=1)
else()
    target_link_libraries(core_libs_supl_lpp PRIVATE absl::flags absl::log)
endif()

# Warnings of the generated C code
if(CMAKE_VERSION VERSION_GREATER "3.3")
    if(CMAKE_C_COMPILER_ID MATCHES "Clang|GNU")
        target_compile_options(core_libs_supl_lpp
            PRIVATE
                $<$<COMPILE_LANGUAGE:C>:-Wno-unused-parameter>
        )
    endif()
    if(CMAKE_C_COMPILER_ID MATCHES "Clang")
        target_compile_options(core_libs_supl_lpp
            PRIVATE
                $<$<COMPILE_LANGUAGE:C>:-Wno-parentheses-equality>
        )
    endif()
endif()

if(ENABLE_CLANG_TIDY)
    if(CLANG_TIDY_EXE)
        set_target_properties(core_libs_supl_lpp
            PROPERTIES
                CXX_CLANG_TIDY "${DO_CLANG_TIDY}"
        )
    endif()
endif()
