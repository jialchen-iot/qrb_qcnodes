# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

set( QRB_QCNODES_SAMPLES
    SampleDemo.cpp
    SampleRealSense.cpp
    SampleRobotBase.cpp
    SampleRobotBaseControl.cpp
    SampleMsgRecorder.cpp
)

if( TARGET QCNodeImu )
    list( APPEND QRB_QCNODES_SAMPLES SampleImu.cpp )
endif()

if( TARGET QCNodeLidar )
    list( APPEND QRB_QCNODES_SAMPLES SampleLidar.cpp )
endif()

# QCNodeSample is defined later in the qcnode build (tests/sample), so the call is deferred.
set( _samples "" )
foreach( _source ${QRB_QCNODES_SAMPLES} )
    get_filename_component( _path ${CMAKE_CURRENT_SOURCE_DIR}/${_source} ABSOLUTE )
    string( APPEND _samples " ${_path}" )
endforeach()
cmake_language( EVAL CODE
    "cmake_language( DEFER DIRECTORY ${CMAKE_SOURCE_DIR} CALL target_sources QCNodeSample PRIVATE${_samples} )" )
