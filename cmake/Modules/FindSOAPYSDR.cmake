# GNSS-SDR is a Global Navigation Satellite System software-defined receiver.
# This file is part of GNSS-SDR.
#
# SPDX-FileCopyrightText: 2011-2026 C. Fernandez-Prades cfernandez(at)cttc.es
# SPDX-License-Identifier: BSD-3-Clause

# Tries to find SoapySDR.
#
# Variables used by this module, they can change the default behaviour and need
# to be set before calling find_package:
#
# SOAPYSDR_ROOT Set this variable to the root installation of
# SoapySDR if the module has problems finding
# the proper installation path.
#
# Variables defined by this module:
#
# SOAPYSDR_FOUND System has SoapySDR libs/headers
# SOAPYSDR_LIBRARIES The SoapySDR libraries (SoapySDR)
# SOAPYSDR_INCLUDE_DIRS The location of SoapySDR headers
# SOAPYSDR_VERSION The detected SoapySDR version
#
# Provides the following imported target:
# Soapysdr::soapysdr
#
# The CMake package configuration file shipped by SoapySDR is not used on
# purpose, since it changes global build settings of the calling project.
#

if(NOT COMMAND feature_summary)
    include(FeatureSummary)
endif()

if(NOT PKG_CONFIG_FOUND)
    include(FindPkgConfig)
endif()

if(NOT DEFINED GNSSSDR_LIB_PATHS)
    include(GnsssdrFindPaths)
endif()

pkg_check_modules(PC_SOAPYSDR QUIET SoapySDR)

if(NOT SOAPYSDR_ROOT)
    set(SOAPYSDR_ROOT_USER_DEFINED /usr)
else()
    set(SOAPYSDR_ROOT_USER_DEFINED ${SOAPYSDR_ROOT})
endif()
if(DEFINED ENV{SOAPYSDR_ROOT})
    set(SOAPYSDR_ROOT_USER_DEFINED
        ${SOAPYSDR_ROOT_USER_DEFINED}
        $ENV{SOAPYSDR_ROOT}
    )
endif()
set(SOAPYSDR_ROOT_USER_DEFINED
    ${SOAPYSDR_ROOT_USER_DEFINED}
    ${CMAKE_INSTALL_PREFIX}
)

set(_SOAPYSDR_INCLUDE_PATHS)
set(_SOAPYSDR_LIB_PATHS)
foreach(_soapysdr_root ${SOAPYSDR_ROOT_USER_DEFINED})
    list(APPEND _SOAPYSDR_INCLUDE_PATHS ${_soapysdr_root}/include)
    list(APPEND _SOAPYSDR_LIB_PATHS ${_soapysdr_root}/lib ${_soapysdr_root}/lib64)
endforeach()

find_path(SOAPYSDR_INCLUDE_DIRS
    NAMES SoapySDR/Device.hpp
    HINTS ${PC_SOAPYSDR_INCLUDEDIR}
    PATHS ${_SOAPYSDR_INCLUDE_PATHS}
          ${GNSSSDR_INCLUDE_PATHS}
)

find_library(SOAPYSDR_LIBRARIES
    NAMES SoapySDR
    HINTS ${PC_SOAPYSDR_LIBDIR}
    PATHS ${_SOAPYSDR_LIB_PATHS}
          ${GNSSSDR_LIB_PATHS}
)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(SOAPYSDR DEFAULT_MSG SOAPYSDR_LIBRARIES SOAPYSDR_INCLUDE_DIRS)

# Version of the library, as reported by pkg-config.
set(SOAPYSDR_VERSION)
set(_SOAPYSDR_VERSION_IS_API FALSE)
if(PC_SOAPYSDR_VERSION)
    string(REGEX MATCH "^[0-9]+\\.[0-9]+\\.[0-9]+" SOAPYSDR_VERSION "${PC_SOAPYSDR_VERSION}")
endif()
# Without pkg-config, only the API version (major.minor) is known.
if(NOT SOAPYSDR_VERSION AND SOAPYSDR_INCLUDE_DIRS)
    set(_SOAPYSDR_VERSION_HEADER "${SOAPYSDR_INCLUDE_DIRS}/SoapySDR/Version.h")
    if(EXISTS "${_SOAPYSDR_VERSION_HEADER}")
        file(STRINGS "${_SOAPYSDR_VERSION_HEADER}"
            _SOAPYSDR_ABI_VERSION_LINE
            REGEX "^#[ \t]*define[ \t]+SOAPY_SDR_ABI_VERSION[ \t]+\"[0-9]+\\.[0-9]+"
        )
        if(_SOAPYSDR_ABI_VERSION_LINE MATCHES "\"([0-9]+\\.[0-9]+)")
            set(SOAPYSDR_VERSION "${CMAKE_MATCH_1}")
            set(_SOAPYSDR_VERSION_IS_API TRUE)
        endif()
    endif()
endif()

if(SOAPYSDR_FOUND AND DEFINED GNSSSDR_SOAPYSDR_MIN_VERSION)
    set(_SOAPYSDR_MIN_VERSION ${GNSSSDR_SOAPYSDR_MIN_VERSION})
    if(_SOAPYSDR_VERSION_IS_API)
        string(REGEX MATCH "^[0-9]+\\.[0-9]+" _SOAPYSDR_MIN_VERSION "${GNSSSDR_SOAPYSDR_MIN_VERSION}")
    endif()
    if(NOT SOAPYSDR_VERSION)
        message(STATUS "SoapySDR was found, but its version could not be determined. GNSS-SDR requires at least v${GNSSSDR_SOAPYSDR_MIN_VERSION}")
        set(SOAPYSDR_FOUND FALSE)
        unset(SOAPYSDR_LIBRARIES CACHE)
        unset(SOAPYSDR_INCLUDE_DIRS CACHE)
    elseif(SOAPYSDR_VERSION VERSION_LESS _SOAPYSDR_MIN_VERSION)
        message(STATUS "SoapySDR v${SOAPYSDR_VERSION} was found, but GNSS-SDR requires at least v${GNSSSDR_SOAPYSDR_MIN_VERSION}. Please upgrade SoapySDR: https://github.com/pothosware/SoapySDR")
        set(SOAPYSDR_FOUND FALSE)
        unset(SOAPYSDR_LIBRARIES CACHE)
        unset(SOAPYSDR_INCLUDE_DIRS CACHE)
    endif()
endif()

if(SOAPYSDR_FOUND AND SOAPYSDR_VERSION)
    set_package_properties(SOAPYSDR PROPERTIES
        DESCRIPTION "Vendor and platform neutral SDR support library (found: v${SOAPYSDR_VERSION})"
    )
else()
    set_package_properties(SOAPYSDR PROPERTIES
        DESCRIPTION "Vendor and platform neutral SDR support library"
    )
endif()

set_package_properties(SOAPYSDR PROPERTIES
    URL "https://github.com/pothosware/SoapySDR"
)

if(SOAPYSDR_FOUND AND NOT TARGET Soapysdr::soapysdr)
    add_library(Soapysdr::soapysdr SHARED IMPORTED)
    set_target_properties(Soapysdr::soapysdr PROPERTIES
        IMPORTED_LINK_INTERFACE_LANGUAGES "CXX"
        IMPORTED_LOCATION "${SOAPYSDR_LIBRARIES}"
        INTERFACE_INCLUDE_DIRECTORIES "${SOAPYSDR_INCLUDE_DIRS}"
        INTERFACE_LINK_LIBRARIES "${SOAPYSDR_LIBRARIES}"
    )
endif()

mark_as_advanced(SOAPYSDR_LIBRARIES SOAPYSDR_INCLUDE_DIRS)
