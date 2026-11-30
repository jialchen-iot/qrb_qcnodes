# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear

# The Xsens MTi interface of the IMU node: XsensDevice, and its implementation on top of the Xsens
# Device API (XDA). Added by source/Node/imu, as it only builds inside a QcNode tree.
#
# XDA is the xspublic library of the Xsens MTi ROS 2 driver (lib/xspublic of xsens_mti_ros2_driver,
# recipes/xsens-mti-ros2-driver of meta-qcom-robotics-sdk, branch ros2 of
# https://github.com/xsenssupport/Xsens_MTi_ROS_Driver_and_Ntrip_Client). It is not installed as a
# library anywhere: the driver builds it inside its source tree with make. This file builds it from
# there instead, with the toolchain of this build and out of the source tree, so XSPUBLIC_ROOT is
# the directory with the sources, the one that holds xstypes/, xscommon/ and xscontroller/:
#
#   cmake -DXSPUBLIC_ROOT=<xsens_mti_ros2_driver>/src/xsens_mti_ros2_driver/lib/xspublic ...
#
# A variable of that name set by the including CMake file, or the environment variable, does as
# well, which suits a recipe. (There is deliberately no set( ... CACHE ) here: under the policies of
# QcNode, CMP0126 old, it would delete the variable the including file set.)
if( NOT XSPUBLIC_ROOT AND DEFINED ENV{XSPUBLIC_ROOT} )
    set( XSPUBLIC_ROOT $ENV{XSPUBLIC_ROOT} )
endif()

if( NOT EXISTS ${XSPUBLIC_ROOT}/xscontroller/xscontrol_def.h )
    message( FATAL_ERROR "The IMU node needs the Xsens Device API (xspublic): set XSPUBLIC_ROOT to "
                         "the lib/xspublic directory of xsens_mti_ros2_driver, the one holding "
                         "xstypes/, xscommon/ and xscontroller/ (now '${XSPUBLIC_ROOT}')." )
endif()
message( STATUS "IMU node: Xsens Device API from ${XSPUBLIC_ROOT}" )

# The sources are built as the Makefiles of xspublic build them: C and C++11, position independent,
# the config headers of xscommon and xscontroller included first. xstypesdynlib.c is for the
# Windows DLL. The warnings of this third party code are not ours to fix, and QcNode builds with
# -Werror.
file( GLOB XSTYPES_SOURCES ${XSPUBLIC_ROOT}/xstypes/*.c ${XSPUBLIC_ROOT}/xstypes/*.cpp )
list( REMOVE_ITEM XSTYPES_SOURCES ${XSPUBLIC_ROOT}/xstypes/xstypesdynlib.c )
file( GLOB XSCOMMON_SOURCES ${XSPUBLIC_ROOT}/xscommon/*.c ${XSPUBLIC_ROOT}/xscommon/*.cpp )
file( GLOB XSCONTROLLER_SOURCES ${XSPUBLIC_ROOT}/xscontroller/*.c ${XSPUBLIC_ROOT}/xscontroller/*.cpp )

add_library( XsensXstypes OBJECT ${XSTYPES_SOURCES} )
add_library( XsensXscommon OBJECT ${XSCOMMON_SOURCES} )
add_library( XsensXscontroller OBJECT ${XSCONTROLLER_SOURCES} )

foreach( XS_LIB XsensXstypes XsensXscommon XsensXscontroller )
    set_target_properties( ${XS_LIB} PROPERTIES POSITION_INDEPENDENT_CODE ON
                                                CXX_STANDARD 11
                                                CXX_STANDARD_REQUIRED ON )
    target_include_directories( ${XS_LIB} SYSTEM PRIVATE ${XSPUBLIC_ROOT} )
    target_compile_options( ${XS_LIB} PRIVATE -w )
endforeach()

# -include files are looked up in the current directory by the Makefiles, here in the include path.
target_include_directories( XsensXscommon SYSTEM PRIVATE ${XSPUBLIC_ROOT}/xscommon )
target_compile_options( XsensXscommon PRIVATE "SHELL:-include xscommon_config.h"
                                              "SHELL:-include xstypes/xsens_compat.h" )
target_include_directories( XsensXscontroller SYSTEM PRIVATE ${XSPUBLIC_ROOT}/xscontroller )
target_compile_options( XsensXscontroller PRIVATE "SHELL:-include xscontrollerconfig.h" )
target_compile_definitions( XsensXscontroller PRIVATE HAVE_JOURNALLER )

# One static library with the wrapper and XDA, so that the objects of the sensor interface reach
# libQCNode.so through the OBJECT library of the node, whatever the order of the objects.
add_library( QCNodeXsensIface STATIC
    XsensIface.cpp
    XsensDeviceXda.cpp
    $<TARGET_OBJECTS:XsensXscontroller>
    $<TARGET_OBJECTS:XsensXscommon>
    $<TARGET_OBJECTS:XsensXstypes>
)

set_property( TARGET QCNodeXsensIface PROPERTY LINKER_LANGUAGE CXX )
set_property( TARGET QCNodeXsensIface PROPERTY POSITION_INDEPENDENT_CODE ON )

target_include_directories( QCNodeXsensIface PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${PROJECT_SOURCE_DIR}/include )
# The headers of xspublic are the ones of the Xsens library: not ours to warn about.
target_include_directories( QCNodeXsensIface SYSTEM PRIVATE ${XSPUBLIC_ROOT} )
target_link_libraries( QCNodeXsensIface PUBLIC pthread dl )
target_compile_options( QCNodeXsensIface PRIVATE -Wall )
