# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

# Lidar QCNode, a vendor-neutral point cloud source.
#
# Built as part of the qcnode build like the Demo node: qcnode's
# source/Node/CMakeLists.txt adds this directory, so QCNodeBase and
# QCNodeSample are qcnode targets and the paths below are relative to this
# repository checked out next to qrb_contracts.
#
# The target name matters: tests/unit_test/Node/lidar/CMakeLists.txt guards on
# TARGET QCNodeLidar, so renaming it here silently drops the unit tests.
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
# QCNodeLidarIface is PUBLIC so that the unit tests see ILidarDriver.hpp and can
# inject a fake driver through the Lidar( DriverFactory_t ) constructor.
target_link_libraries( QCNodeLidar PUBLIC QCNodeBase qrb_contracts::qrb_contracts QCNodeLidarIface )
target_compile_options( QCNodeLidar PRIVATE -Wall )

install( FILES ${QRB_LIDAR_HEADERS} DESTINATION include/QC/Node )

# Add the Lidar sample to QCNodeSample so that it can be run by `qcrun ./bin/QCNodeSampleApp -t Lidar`.
# QCNodeSample is defined later in the qcnode build (tests/sample), so defer the call. The path is
# expanded here because variables in a deferred call are evaluated at the time it runs.
#
# OBJECT libraries are not transitive: whoever links QCNodeLidar into a shared
# library or executable (libQCNode.so through the Yocto hook, the unit tests)
# must link QCNodeLidarIface as well.
get_filename_component( QRB_LIDAR_SAMPLE ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/sample/SampleLidar.cpp ABSOLUTE )
cmake_language( EVAL CODE "cmake_language( DEFER DIRECTORY ${CMAKE_SOURCE_DIR} CALL target_sources QCNodeSample PRIVATE ${QRB_LIDAR_SAMPLE} )" )
