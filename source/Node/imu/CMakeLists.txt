# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

# Built as part of the qcnode build, which adds this directory the way it adds source/Node/realsense:
# at project() time, for instance from a CMAKE_PROJECT_qcnode_INCLUDE hook, so before QcNode defines
# its own targets. See "Build from source" in the README.
#
# The directory can be added by source/Node/CMakeLists.txt and by a hook of the QcNode build both:
# the second time there is nothing to do.
if( TARGET QCNodeImu )
    return()
endif()

# The repository configured on its own has no QcNode tree to build against: nothing to do then, the
# tests drop out as well.
if( NOT EXISTS ${PROJECT_SOURCE_DIR}/include/QC/Node/NodeBase.hpp )
    message( STATUS "IMU node: not inside a QcNode tree, not built" )
    return()
endif()

set( QRB_QCNODES_INCLUDE ${CMAKE_CURRENT_SOURCE_DIR}/../../../include )
set( QRB_CONTRACTS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../../qrb_contracts )

# The IMU samples are qrb_contracts descriptors.
if( NOT TARGET qrb_contracts::qrb_contracts )
    add_subdirectory( ${QRB_CONTRACTS_DIR} qrb_contracts )
endif()

# The Xsens MTi interface, with the Xsens Device API (xspublic) it is built on: XSPUBLIC_ROOT, see
# source/Library/XsensIface/CMakeLists.txt.
if( NOT TARGET QCNodeXsensIface )
    add_subdirectory( ${CMAKE_CURRENT_SOURCE_DIR}/../../Library/XsensIface XsensIface )
endif()

set( QRB_IMU_HEADERS ${QRB_QCNODES_INCLUDE}/QC/Node/Imu.hpp )

add_library( QCNodeImu OBJECT
    Imu.cpp
    ImuConfig.cpp
    ImuMonitoring.cpp
    ImuImpl.cpp
)

set_property( TARGET QCNodeImu PROPERTY LINKER_LANGUAGE CXX )
set_property( TARGET QCNodeImu PROPERTY POSITION_INDEPENDENT_CODE ON )

target_include_directories( QCNodeImu PUBLIC ${PROJECT_SOURCE_DIR}/include ${QRB_QCNODES_INCLUDE} )
# PUBLIC so that libQCNode.so, which links this OBJECT library, links the sensor interface, and its
# users see the qrb_contracts descriptors the node delivers.
target_link_libraries( QCNodeImu PUBLIC QCNodeBase qrb_contracts::qrb_contracts QCNodeXsensIface
                       pthread )
target_compile_options( QCNodeImu PRIVATE -Wall )

install( FILES ${QRB_IMU_HEADERS} DESTINATION include/QC/Node )

# Add the IMU sample to QCNodeSample so that it can be run by `qcrun ./bin/QCNodeSampleApp -t Imu`.
# QCNodeSample is defined later in the qcnode build (tests/sample), so defer the call. The path is
# expanded here because variables in a deferred call are evaluated at the time it runs.
get_filename_component( QRB_IMU_SAMPLE ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/sample/SampleImu.cpp ABSOLUTE )
cmake_language( EVAL CODE "cmake_language( DEFER DIRECTORY ${CMAKE_SOURCE_DIR} CALL target_sources QCNodeSample PRIVATE ${QRB_IMU_SAMPLE} )" )
