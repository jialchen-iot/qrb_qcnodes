// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file UgvRangerRobot.cpp
 * @brief RangerRobotIfs backed by westonrobot::RangerRobot of the AgileX ugv_sdk.
 */

#include "RangerRobotIfs.hpp"

#include "ugv_sdk/mobile_robot/ranger_robot.hpp"

namespace QC
{
namespace libs
{
namespace RangerIface
{

namespace
{

westonrobot::RangerRobot::Variant ToUgvVariant( RangerVariant_e variant )
{
    westonrobot::RangerRobot::Variant ugvVariant = westonrobot::RangerRobot::Variant::kRanger;
    switch ( variant )
    {
        case RANGER_VARIANT_MINI_V1:
            ugvVariant = westonrobot::RangerRobot::Variant::kRangerMiniV1;
            break;
        case RANGER_VARIANT_MINI_V2:
            ugvVariant = westonrobot::RangerRobot::Variant::kRangerMiniV2;
            break;
        case RANGER_VARIANT_MINI_V3:
            ugvVariant = westonrobot::RangerRobot::Variant::kRangerMiniV3;
            break;
        default:
            break;
    }
    return ugvVariant;
}

class UgvRangerRobot final : public RangerRobotIfs
{
public:
    explicit UgvRangerRobot( RangerVariant_e variant ) : m_robot( ToUgvVariant( variant ) ) {}
    ~UgvRangerRobot() override = default;

    UgvRangerRobot( const UgvRangerRobot & ) = delete;
    UgvRangerRobot &operator=( const UgvRangerRobot & ) = delete;

    bool Connect( const std::string &canName ) override { return m_robot.Connect( canName ); }

    void EnableCommandedMode() override { m_robot.EnableCommandedMode(); }

    void SetMotionMode( uint8_t mode ) override { m_robot.SetMotionMode( mode ); }

    void SetMotionCommand( double linearVel, double steerAngle, double angularVel ) override
    {
        m_robot.SetMotionCommand( linearVel, steerAngle, angularVel );
    }

    RangerCoreState_t GetCoreState() override
    {
        westonrobot::RangerCoreState state = m_robot.GetRobotState();
        RangerCoreState_t out{};
        out.vehicleState = static_cast<uint8_t>( state.system_state.vehicle_state );
        out.controlMode = static_cast<uint8_t>( state.system_state.control_mode );
        out.errorCode = state.system_state.error_code;
        out.batteryVoltage = state.system_state.battery_voltage;
        out.linearVelocity = state.motion_state.linear_velocity;
        out.angularVelocity = state.motion_state.angular_velocity;
        out.lateralVelocity = state.motion_state.lateral_velocity;
        out.steeringAngle = state.motion_state.steering_angle;
        out.motionMode = state.motion_mode_state.motion_mode;
        return out;
    }

    RangerActuatorState_t GetActuatorState() override
    {
        westonrobot::RangerActuatorState state = m_robot.GetActuatorState();
        RangerActuatorState_t out{};
        out.motorAngles[0] = state.motor_angles.angle_5;
        out.motorAngles[1] = state.motor_angles.angle_6;
        out.motorAngles[2] = state.motor_angles.angle_7;
        out.motorAngles[3] = state.motor_angles.angle_8;
        out.motorSpeeds[0] = state.motor_speeds.speed_1;
        out.motorSpeeds[1] = state.motor_speeds.speed_2;
        out.motorSpeeds[2] = state.motor_speeds.speed_3;
        out.motorSpeeds[3] = state.motor_speeds.speed_4;
        for ( uint32_t i = 0; i < RANGER_ACTUATOR_NUM; i++ )
        {
            out.hs[i].rpm = state.actuator_hs_state[i].rpm;
            out.hs[i].current = state.actuator_hs_state[i].current;
            out.hs[i].pulseCount = state.actuator_hs_state[i].pulse_count;
            out.ls[i].driverVoltage = state.actuator_ls_state[i].driver_voltage;
            out.ls[i].driverTemp = state.actuator_ls_state[i].driver_temp;
            out.ls[i].motorTemp = state.actuator_ls_state[i].motor_temp;
            out.ls[i].driverState = state.actuator_ls_state[i].driver_state;
        }
        return out;
    }

    RangerBmsState_t GetBmsState() override
    {
        westonrobot::RangerCommonSensorState state = m_robot.GetCommonSensorState();
        RangerBmsState_t out{};
        out.batterySoc = state.bms_basic_state.battery_soc;
        out.batterySoh = state.bms_basic_state.battery_soh;
        out.voltage = state.bms_basic_state.voltage;
        out.current = state.bms_basic_state.current;
        out.temperature = state.bms_basic_state.temperature;
        return out;
    }

private:
    westonrobot::RangerRobot m_robot;
};

}   // namespace

std::unique_ptr<RangerRobotIfs> CreateUgvRangerRobot( RangerVariant_e variant )
{
    return std::make_unique<UgvRangerRobot>( variant );
}

}   // namespace RangerIface
}   // namespace libs
}   // namespace QC
