# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

# Vendor-neutral lidar driver layer used by the Lidar QCNode.
#
# ILidarDriver.hpp includes no vendor SDK header, so the node and its unit
# tests build against the interface alone. CreateLidarDriver() only knows the
# drivers whose SDK was found here; adding a sensor is one more
# find/if block plus one entry in LidarDriverFactory.cpp.
#
# This file is pulled in by source/Node/lidar/CMakeLists.txt, which is built
# from the qcnode tree like the Demo node, so QCNodeBase (DataTree, Logger) is
# already defined.

if( TARGET QCNodeLidarIface )
    return()
endif()

# A static library, as QCNodeXsensIface of the IMU node: its objects reach libQCNode.so and the
# unit tests through the PUBLIC link of the OBJECT library of the node, which an OBJECT library
# here would not.
add_library( QCNodeLidarIface STATIC LidarDriverFactory.cpp )

set_property( TARGET QCNodeLidarIface PROPERTY LINKER_LANGUAGE CXX )
set_property( TARGET QCNodeLidarIface PROPERTY POSITION_INDEPENDENT_CODE ON )
target_include_directories( QCNodeLidarIface PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} )
target_link_libraries( QCNodeLidarIface PUBLIC QCNodeBase )
target_compile_options( QCNodeLidarIface PRIVATE -Wall )

# --- Livox-SDK2 (MID-360, HAP) ------------------------------------------------
# Livox-SDK2 installs liblivox_lidar_sdk_shared.so and livox_lidar_*.h; point
# LIVOX_SDK2_ROOT at a non-standard install prefix if needed.
find_path( LIVOX_SDK2_INCLUDE_DIR livox_lidar_api.h
           HINTS ${LIVOX_SDK2_ROOT} PATH_SUFFIXES include )
find_library( LIVOX_SDK2_LIBRARY livox_lidar_sdk_shared
              HINTS ${LIVOX_SDK2_ROOT} PATH_SUFFIXES lib )

if( LIVOX_SDK2_INCLUDE_DIR AND LIVOX_SDK2_LIBRARY )
    message( STATUS "QCNodeLidarIface: livox driver, ${LIVOX_SDK2_LIBRARY}" )
    target_sources( QCNodeLidarIface PRIVATE LivoxDriver.cpp )
    target_include_directories( QCNodeLidarIface PRIVATE ${LIVOX_SDK2_INCLUDE_DIR} )
    target_compile_definitions( QCNodeLidarIface PRIVATE QRB_LIDAR_DRIVER_LIVOX )
    target_link_libraries( QCNodeLidarIface PUBLIC ${LIVOX_SDK2_LIBRARY} )
else()
    message( STATUS "QCNodeLidarIface: Livox-SDK2 not found, livox driver disabled" )
endif()
