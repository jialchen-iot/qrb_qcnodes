// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file RangerKinematics.hpp
 * @brief The velocity command and odometry computations of ranger_ros2, as pure functions.
 *
 * Ported from ranger_base/src/ranger_messenger.cpp (TwistCmdCallback, CalculateSteeringAngle,
 * UpdateOdometry, ConvertInnerAngleToCentral) and ranger_base/include/ranger_base/
 * kinematics_model.hpp of https://github.com/agilexrobotics/ranger_ros2, with the same arithmetic
 * so that the node behaves as ranger_base_node. They hold no state of their own: what ranger_ros2
 * keeps in members or function statics is passed in and out, which lets the unit tests check them
 * without a robot.
 */

#ifndef QRB_RANGER_KINEMATICS_HPP
#define QRB_RANGER_KINEMATICS_HPP

#include "QRB/Memory/Common/Types.hpp"
#include "RangerParams.hpp"

#include <cstdint>

namespace QC
{
namespace Node
{
namespace RangerKinematics
{

/** @brief The motion modes, the MOTION_MODE_* constants of ranger_msgs. */
static constexpr uint8_t kMotionModeDualAckerman = 0;
static constexpr uint8_t kMotionModeParallel = 1;
static constexpr uint8_t kMotionModeSpinning = 2;
static constexpr uint8_t kMotionModeSideSlip = 3;

/** @brief What a velocity command asks of the robot: one SetMotionMode(), one SetMotionCommand().
 */
typedef struct
{
    uint8_t motionMode; /**< The mode for SetMotionMode(), also the new node motion mode */
    double linear;      /**< SetMotionCommand() linear_vel */
    double steer;       /**< SetMotionCommand() steer_angle */
    double angular;     /**< SetMotionCommand() angular_vel */
} MotionCommand_t;

/** @brief The planar odometry state: position in the odom frame and heading. */
typedef struct
{
    double x;
    double y;
    double theta;
} Pose2_t;

/**
 * @brief The steering angle of the inner wheel for an Ackermann turn, CalculateSteeringAngle().
 * @param[in] linearX   Twist linear.x (m/s).
 * @param[in] angularZ  Twist angular.z (rad/s).
 * @param[in] params    The robot parameters.
 * @param[out] radius   The turn radius, infinity when not turning.
 * @return The steering angle (rad), at most 40 degrees, signed as the turn.
 */
double CalculateSteeringAngle( double linearX, double angularZ, const RangerRobotParams_t &params,
                               double &radius );

/** @brief The central steering angle of the inner wheel angle @p angle,
 * ConvertInnerAngleToCentral(). */
double ConvertInnerAngleToCentral( double angle, const RangerRobotParams_t &params );

/**
 * @brief The motion mode and motion command of one velocity command, TwistCmdCallback().
 * @param[in] twist        The velocity command.
 * @param[in] model        The robot model.
 * @param[in] params       The robot parameters.
 * @param[in,out] lastNonzeroX  The last non-zero linear.x seen, 1.0 initially. ranger_ros2 keeps
 *                              it in a function static.
 * @return The command.
 */
MotionCommand_t ComputeMotionCommand( const QRB::Memory::Twist_t &twist, RangerModel_e model,
                                      const RangerRobotParams_t &params, double &lastNonzeroX );

/**
 * @brief Integrate the odometry over @p dt seconds, the first half of UpdateOdometry().
 *
 * Runge-Kutta 4 with 10 steps, as ranger_ros2 does with boost odeint. A motion mode outside the
 * four of ranger_msgs leaves the pose unchanged. A @p dt that is not positive does too.
 *
 * @param[in,out] pose  The pose.
 * @param[in] motionMode  The motion mode the robot moves in.
 * @param[in] linear    Feedback linear velocity (m/s).
 * @param[in] angular   Feedback angular velocity (rad/s).
 * @param[in] angle     Feedback steering angle (rad).
 * @param[in] dt        Time since the last update (s).
 * @param[in] params    The robot parameters.
 */
void IntegrateOdometry( Pose2_t &pose, uint8_t motionMode, double linear, double angular,
                        double angle, double dt, const RangerRobotParams_t &params );

/**
 * @brief The twist of the odometry message, the second half of UpdateOdometry().
 * @return The twist in the base frame; zero for a motion mode outside the four of ranger_msgs.
 */
QRB::Memory::Twist_t ComputeOdometryTwist( uint8_t motionMode, double linear, double angular,
                                           double angle, const RangerRobotParams_t &params );

/** @brief The orientation of heading @p yaw, as tf2::Quaternion::setRPY( 0, 0, yaw ). */
QRB::Memory::Quaternion_t QuaternionFromYaw( double yaw );

}   // namespace RangerKinematics
}   // namespace Node
}   // namespace QC

#endif   // QRB_RANGER_KINEMATICS_HPP
