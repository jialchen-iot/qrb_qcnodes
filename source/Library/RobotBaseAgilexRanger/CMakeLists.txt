# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

# The agilex_ranger RobotBase driver: AgileX Ranger and Ranger Mini V1/V2/V3
# over CAN, through the AgileX ugv_sdk (Apache-2.0).
find_package( ugv_sdk REQUIRED )

# The driver: RangerRobotIfs and its ugv_sdk implementation, the Ranger
# kinematics, and the RobotBaseDriverIfs on top. An OBJECT library, so that the
# RobotBaseDriverRegistrar of AgilexRangerDriver.cpp is linked in and registers
# the driver.
add_library( QCNodeRobotBaseAgilexRanger OBJECT
    AgilexRangerDriver.cpp
    RangerKinematics.cpp
    RangerParams.cpp
    UgvRangerRobot.cpp
)
set_property( TARGET QCNodeRobotBaseAgilexRanger PROPERTY POSITION_INDEPENDENT_CODE ON )
target_include_directories( QCNodeRobotBaseAgilexRanger PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} )
target_link_libraries( QCNodeRobotBaseAgilexRanger
    PUBLIC QCNodeRobotBase
    PRIVATE ugv_sdk )
target_compile_options( QCNodeRobotBaseAgilexRanger PRIVATE -Wall )
