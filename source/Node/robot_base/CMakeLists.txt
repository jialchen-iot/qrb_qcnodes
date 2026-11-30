# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

# The RobotBase QCNode, a generic mobile robot base driver. It depends on
# qcnode and qrb_contracts only; the robots are reached through the drivers of
# source/Library/RobotBase*/.
#
# Built as part of the qcnode build (see qcnode/source/Node/CMakeLists.txt)

set( QRB_CONTRACTS_DIR ${QRB_QCNODES_ROOT}/../qrb_contracts )
if( NOT TARGET qrb_contracts::qrb_contracts )
    add_subdirectory( ${QRB_CONTRACTS_DIR} ${CMAKE_BINARY_DIR}/qrb_contracts )
endif()

# An OBJECT library, as QCNodeDemo: linked from a static archive, nothing would
# reference the NodeRegistrar of RobotBase.cpp and the node would never register.
add_library( QCNodeRobotBase OBJECT
    RobotBase.cpp
    RobotBaseConfig.cpp
    RobotBaseDriver.cpp
    RobotBaseImpl.cpp
    RobotBaseMonitoring.cpp
)
set_property( TARGET QCNodeRobotBase PROPERTY LINKER_LANGUAGE CXX )
set_property( TARGET QCNodeRobotBase PROPERTY POSITION_INDEPENDENT_CODE ON )

target_include_directories( QCNodeRobotBase
    PUBLIC ${PROJECT_SOURCE_DIR}/include ${QRB_QCNODES_ROOT}/include
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries( QCNodeRobotBase PUBLIC QCNodeBase qrb_contracts::qrb_contracts )
target_compile_options( QCNodeRobotBase PRIVATE -Wall )

install( FILES ${QRB_QCNODES_ROOT}/include/QC/Node/RobotBase.hpp
               ${QRB_QCNODES_ROOT}/include/QC/Node/RobotBaseDriver.hpp
         DESTINATION include/QC/Node )

# Add the RobotBase sample to QCNodeSample so that `qcrun QCNodeSampleApp -t RobotBase`
# runs it. QCNodeSample is defined later in the qcnode build (tests/sample).
get_filename_component( QRB_ROBOT_BASE_SAMPLE ${QRB_QCNODES_ROOT}/tests/sample/SampleRobotBase.cpp ABSOLUTE )
cmake_language( EVAL CODE
    "cmake_language( DEFER DIRECTORY ${CMAKE_SOURCE_DIR} CALL target_sources QCNodeSample PRIVATE ${QRB_ROBOT_BASE_SAMPLE} )" )
