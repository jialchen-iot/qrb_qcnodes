// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "RangerKinematics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>

#include <boost/numeric/odeint.hpp>

namespace QC
{
namespace Node
{
namespace RangerKinematics
{

namespace
{

// The state of the models of kinematics_model.hpp: x, y, theta. A fixed-size array instead of the
// std::vector of ranger_ros2, so that integrating does not allocate; the arithmetic is the same.
using State = std::array<double, 3>;

// Integrate @p model from 0 to @p dt in 10 steps of Runge-Kutta 4, as ranger_ros2 does.
template<typename Model>
void Integrate( Pose2_t &pose, Model model, double dt )
{
    State x = { pose.x, pose.y, pose.theta };
    // integrate_const() takes the stepper by value; passing it by reference saves copying its
    // stage buffers, which GCC reports as a copy of uninitialized memory. The buffers are scratch
    // space, written before they are read, so the result is the same.
    boost::numeric::odeint::runge_kutta4<State> stepper;
    boost::numeric::odeint::integrate_const( std::ref( stepper ), model, x, 0.0, dt,
                                             ( dt / 10.0 ) );
    pose.x = x[0];
    pose.y = x[1];
    pose.theta = x[2];
}

// DualAckermanModel of kinematics_model.hpp.
struct DualAckermanModel
{
    double L;
    double v;
    double phi;
    void operator()( const State &x, State &xd, double ) const
    {
        xd[0] = v * std::cos( phi ) * std::cos( x[2] );
        xd[1] = v * std::cos( phi ) * std::sin( x[2] );
        xd[2] = 2 * v * std::sin( phi ) / L;
    }
};

// ParallelModel of kinematics_model.hpp.
struct ParallelModel
{
    double v;
    double phi;
    void operator()( const State &x, State &xd, double ) const
    {
        xd[0] = v * std::cos( x[2] + phi );
        xd[1] = v * std::sin( x[2] + phi );
        xd[2] = 0;
    }
};

// SpinningModel of kinematics_model.hpp.
struct SpinningModel
{
    double w;
    void operator()( const State &, State &xd, double ) const
    {
        xd[0] = 0;
        xd[1] = 0;
        xd[2] = w;
    }
};

double Clamp( double value, double limit )
{
    if ( value > limit )
    {
        value = limit;
    }
    if ( value < -limit )
    {
        value = -limit;
    }
    return value;
}

}   // namespace

double CalculateSteeringAngle( double linearX, double angularZ, const RangerRobotParams_t &params,
                               double &radius )
{
    double linear = std::abs( linearX );
    double angular = std::abs( angularZ );

    if ( angular < 1e-6 )
    {
        radius = std::numeric_limits<double>::infinity();
        return 0.0;
    }
    // Circular motion
    radius = linear / angular;
    int k = ( angularZ * linearX ) >= 0 ? 1 : -1;

    double l = params.wheelbase;
    double phi_i = std::atan( ( l / 2 ) / radius );

    const double max_phi_rad = 40.0 * M_PI / 180.0;
    phi_i = std::min( phi_i, max_phi_rad );

    return k * phi_i;
}

double ConvertInnerAngleToCentral( double angle, const RangerRobotParams_t &params )
{
    double phi = 0;
    double phi_i = std::abs( angle );

    phi = std::atan( params.wheelbase * std::sin( phi_i ) /
                     ( params.wheelbase * std::cos( phi_i ) + params.track * std::sin( phi_i ) ) );

    phi *= angle >= 0 ? 1.0 : -1.0;
    return phi;
}

MotionCommand_t ComputeMotionCommand( const QRB::Memory::Twist_t &twist, RangerModel_e model,
                                      const RangerRobotParams_t &params, double &lastNonzeroX )
{
    const double x = twist.linear.x;
    const double y = twist.linear.y;
    MotionCommand_t cmd = { kMotionModeDualAckerman, 0.0, 0.0, 0.0 };
    double steer_cmd = 0.0;
    double radius = 0.0;

    // Switch the motion mode from the twist. ranger_ros2 first returns when parking on a Mini V2,
    // but nothing in ranger_ros2 ever sets parking_mode_, so that branch is left out.
    if ( y != 0 )
    {
        if ( ( x == 0.0 ) && ( RANGER_MODEL_MINI_V1 == model ) )
        {
            cmd.motionMode = kMotionModeSideSlip;
        }
        else
        {
            cmd.motionMode = kMotionModeParallel;
        }
    }
    else
    {
        steer_cmd = CalculateSteeringAngle( x, twist.angular.z, params, radius );
        // Use minimum turn radius to switch between dual ackerman and spinning mode
        if ( radius < params.minTurnRadius )
        {
            cmd.motionMode = kMotionModeSpinning;
        }
        else
        {
            cmd.motionMode = kMotionModeDualAckerman;
        }
    }

    switch ( cmd.motionMode )
    {
        case kMotionModeDualAckerman:
        {
            cmd.linear = x;
            cmd.steer = Clamp( steer_cmd, params.maxSteerAngleAckermann );
            break;
        }
        case kMotionModeParallel:
        {
            steer_cmd = std::atan( y / x );

            if ( x != 0.0 )
            {
                lastNonzeroX = x;
            }

            if ( std::signbit( x ) )
            {
                steer_cmd = -steer_cmd;
            }

            steer_cmd = Clamp( steer_cmd, params.maxSteerAngleParallel );

            double vel = 1.0;
            if ( ( x == 0.0 ) && ( y != 0.0 ) )
            {
                if ( std::signbit( lastNonzeroX ) )
                {
                    steer_cmd = -std::abs( steer_cmd );
                }
                else
                {
                    steer_cmd = std::abs( steer_cmd );
                }
                vel = y >= 0 ? 1.0 : -1.0;
            }
            else
            {
                vel = x >= 0 ? 1.0 : -1.0;
            }
            cmd.linear = vel * std::sqrt( x * x + y * y );
            cmd.steer = steer_cmd;
            break;
        }
        case kMotionModeSpinning:
        {
            cmd.angular = Clamp( twist.angular.z, params.maxAngularSpeed );
            break;
        }
        case kMotionModeSideSlip:
        default:
        {
            cmd.angular = Clamp( y, params.maxLinearSpeed );
            break;
        }
    }

    return cmd;
}

void IntegrateOdometry( Pose2_t &pose, uint8_t motionMode, double linear, double angular,
                        double angle, double dt, const RangerRobotParams_t &params )
{
    // A zero step would never end the integration; ranger_ros2 never sees one since two ROS clock
    // reads always differ.
    if ( !( dt > 0.0 ) )
    {
        return;
    }

    if ( kMotionModeDualAckerman == motionMode )
    {
        Integrate( pose,
                   DualAckermanModel{ params.wheelbase, linear,
                                      ConvertInnerAngleToCentral( angle, params ) },
                   dt );
    }
    else if ( ( kMotionModeParallel == motionMode ) || ( kMotionModeSideSlip == motionMode ) )
    {
        double phi = ( kMotionModeSideSlip == motionMode ) ? M_PI / 2.0 : angle;
        Integrate( pose, ParallelModel{ linear, phi }, dt );
    }
    else if ( kMotionModeSpinning == motionMode )
    {
        Integrate( pose, SpinningModel{ angular }, dt );
    }
}

QRB::Memory::Twist_t ComputeOdometryTwist( uint8_t motionMode, double linear, double angular,
                                           double angle, const RangerRobotParams_t &params )
{
    QRB::Memory::Twist_t twist;

    if ( kMotionModeDualAckerman == motionMode )
    {
        twist.linear.x = linear;
        twist.linear.y = 0.0;
        twist.angular.z = 2 * linear * std::sin( ConvertInnerAngleToCentral( angle, params ) ) /
                          params.wheelbase;
    }
    else if ( ( kMotionModeParallel == motionMode ) || ( kMotionModeSideSlip == motionMode ) )
    {
        double phi = angle;
        if ( kMotionModeSideSlip == motionMode )
        {
            phi = M_PI / 2.0;
        }
        twist.linear.x = linear * std::cos( phi );
        twist.linear.y = linear * std::sin( phi );
        twist.angular.z = 0;
    }
    else if ( kMotionModeSpinning == motionMode )
    {
        twist.linear.x = 0;
        twist.linear.y = 0;
        twist.angular.z = angular;
    }

    return twist;
}

QRB::Memory::Quaternion_t QuaternionFromYaw( double yaw )
{
    // tf2::Quaternion::setRPY( 0, 0, yaw ) with roll = pitch = 0.
    QRB::Memory::Quaternion_t q;
    q.x = 0.0;
    q.y = 0.0;
    q.z = std::sin( yaw * 0.5 );
    q.w = std::cos( yaw * 0.5 );
    return q;
}

}   // namespace RangerKinematics
}   // namespace Node
}   // namespace QC
