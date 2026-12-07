# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

# Lidar QCNode, a vendor-neutral point cloud source.
#
# Built as part of the qcnode build like the Demo node: qcnode's
# source/Node/CMakeLists.txt adds this directory, so QCNodeBase is a qcnode
# target and the paths below are relative to this repository checked out next
# to qrb_contracts. tests/sample/CMakeLists.txt adds SampleLidar.cpp to
# QCNodeSample when this target exists.
#
# The target name matters: tests/unit_test/Node/lidar/CMakeLists.txt guards on
# TARGET QCNodeLidar, so renaming it here silently drops the unit tests.
#
# The directory can be added by source/Node/CMakeLists.txt and by a hook of the QcNode build both:
# the second time there is nothing to do.
if( TARGET QCNodeLidar )
    return()
endif()

# The repository configured on its own has no QcNode tree to build against: nothing to do then, the
# tests drop out as well.
if( NOT EXISTS ${PROJECT_SOURCE_DIR}/include/QC/Node/NodeBase.hpp )
    message( STATUS "Lidar node: not inside a QcNode tree, not built" )
    return()
endif()

if( NOT DEFINED QRB_QCNODES_ROOT )
    get_filename_component( QRB_QCNODES_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../.. ABSOLUTE )
endif()
set( QRB_QCNODES_INCLUDE ${QRB_QCNODES_ROOT}/include )
set( QRB_CONTRACTS_DIR ${QRB_QCNODES_ROOT}/../qrb_contracts )

if( NOT TARGET qrb_contracts::qrb_contracts )
    add_subdirectory( ${QRB_CONTRACTS_DIR} qrb_contracts )
endif()

# The vendor-neutral driver layer and the drivers whose SDK is found.
if( NOT TARGET QCNodeLidarIface )
    add_subdirectory( ${QRB_QCNODES_ROOT}/source/Library/LidarIface QCNodeLidarIface )
endif()

set( QRB_LIDAR_HEADERS ${QRB_QCNODES_INCLUDE}/QC/Node/Lidar.hpp )

add_library( QCNodeLidar OBJECT
    Lidar.cpp
    LidarConfig.cpp
    LidarImpl.cpp
    LidarMonitoring.cpp
)

set_property( TARGET QCNodeLidar PROPERTY LINKER_LANGUAGE CXX )
set_property( TARGET QCNodeLidar PROPERTY POSITION_INDEPENDENT_CODE ON )

target_include_directories( QCNodeLidar PUBLIC ${PROJECT_SOURCE_DIR}/include ${QRB_QCNODES_INCLUDE} )
# PUBLIC so that libQCNode.so and the unit tests, which link this OBJECT library, link the driver
# layer, the unit tests see ILidarDriver.hpp to inject a fake driver through the
# Lidar( DriverFactory_t ) constructor, and the users see the qrb_contracts descriptors.
target_link_libraries( QCNodeLidar PUBLIC QCNodeBase qrb_contracts::qrb_contracts QCNodeLidarIface )
target_compile_options( QCNodeLidar PRIVATE -Wall )

install( FILES ${QRB_LIDAR_HEADERS} DESTINATION include/QC/Node )
