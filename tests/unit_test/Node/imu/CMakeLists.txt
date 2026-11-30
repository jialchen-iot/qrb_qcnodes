# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

# Unit tests of the IMU QCNode, on the layout of ../lidar/. They run on the host, without a sensor
# and without the Xsens Device API: Mock/MockXsensDevice.hpp stands in for the sensor, through the
# SetDeviceFactory() of source/Library/XsensIface.
#
# The guard is what lets every node test sit in the build unconditionally: when the node library
# has not been built -- a disabled feature, or a configure in which the QcNode targets are absent --
# the directory drops out quietly instead of failing to link.
if( NOT TARGET QCNodeImu )
    return()
endif()

if( NOT QRB_QCNODES_ROOT )
    get_filename_component( QRB_QCNODES_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../../.. ABSOLUTE )
endif()

set( HEADERS_DIR ${QRB_QCNODES_ROOT}/include                     # this repository's public headers
                 ${QRB_QCNODES_ROOT}/source/Node/imu             # the node's private headers, ImuImpl.hpp
                 ${QRB_QCNODES_ROOT}/source/Library/XsensIface   # the sensor interface, XsensIface.hpp
                 ${CMAKE_CURRENT_SOURCE_DIR}/Mock                # MockXsensDevice.hpp
)

add_executable( gtest_NodeImu gtest_NodeImu.cpp )
target_include_directories( gtest_NodeImu PUBLIC ${HEADERS_DIR} )
target_link_libraries( gtest_NodeImu gtest QCNodeImu )
install( TARGETS gtest_NodeImu DESTINATION bin )

# gtest_main is deliberately not linked: gtest_NodeImu.cpp carries its own
# main(), so the same sources can also be folded into the aggregated binary
# that compiles every node's cases into one executable. Uncomment to join it --
# the GTEST_QCNODE compile definition is what suppresses the local main().
#
# set( GTEST_QCNODE_SOURCES ${GTEST_QCNODE_SOURCES}
#      ${CMAKE_CURRENT_SOURCE_DIR}/gtest_NodeImu.cpp
#      PARENT_SCOPE )
