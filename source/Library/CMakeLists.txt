# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

# RobotBase drivers, RobotBase<Vendor><Robot>. Each implements
# RobotBaseDriverIfs (include/QC/Node/RobotBaseDriver.hpp) and registers itself
# with the RobotBase node by name: the node does not link them, so each can be
# left out with its option, and with it the vendor SDK it fetches.
option( ENABLE_ROBOT_BASE_AGILEX
    "Build the agilex_ranger RobotBase driver (fetches the AgileX ugv_sdk)" ON )
if( ENABLE_ROBOT_BASE_AGILEX )
    add_subdirectory(RobotBaseAgilexRanger)
endif()
