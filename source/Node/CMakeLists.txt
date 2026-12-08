# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

# Scaffolding placeholder -- one add_subdirectory() per node, added here as
# each node lands.

add_subdirectory(Base)
add_subdirectory(common)
add_subdirectory(demo)

# The IMU node is built on the Xsens Device API, whose sources are not part of QcNode: it is built
# when XSPUBLIC_ROOT, as a variable or in the environment, tells where they are. A configuration
# without them builds the other nodes, as it did before the IMU node landed. The directory itself
# insists on the sources, so that a node asked for by name, e.g. from a hook of the QcNode build,
# does not silently go missing.
if( XSPUBLIC_ROOT OR DEFINED ENV{XSPUBLIC_ROOT} )
    add_subdirectory(imu)
else()
    message( STATUS "IMU node: XSPUBLIC_ROOT is not set, not built" )
endif()

add_subdirectory(lidar)
add_subdirectory(realsense)
add_subdirectory(robot_base)
