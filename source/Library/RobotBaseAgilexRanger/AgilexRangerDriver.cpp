// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file AgilexRangerDriver.cpp
 * @brief The agilex_ranger RobotBase driver: AgileX Ranger, Ranger Mini V1, V2 and V3 over CAN.
 *
 * It does what ranger_base_node of https://github.com/agilexrobotics/ranger_ros2 does on top of
 * the generic RobotBase node: the velocity command to motion mode and motion command mapping, its
 * own odometry (the RK4 models of ranger_ros2), and the ranger_msgs status outputs system_state,
 * motion_state and actuator_state. See docs/robot_base.md.
 *
 * Driver parameters (the "driver" object):
 *   type         agilex_ranger
 *   port_name    CAN interface, default can0
 *   robot_model  ranger (default), ranger_mini_v1, ranger_mini_v2, ranger_mini_v3
 */

#include "AgilexRangerDriver.hpp"

#include "QC/Infras/Log/Logger.hpp"

#include <chrono>
#include <functional>
#include <limits>

namespace QC
{
namespace Node
{

using namespace QC::libs::RangerIface;

namespace
{

const RobotBaseDriverRegistrar<AgilexRangerDriver> g_registerAgilexRanger{ "agilex_ranger" };

RangerVariant_e ToVariant( RangerModel_e model )
{
    RangerVariant_e variant = RANGER_VARIANT_RANGER;
    switch ( model )
    {
        case RANGER_MODEL_MINI_V1:
            variant = RANGER_VARIANT_MINI_V1;
            break;
        case RANGER_MODEL_MINI_V2:
            variant = RANGER_VARIANT_MINI_V2;
            break;
        case RANGER_MODEL_MINI_V3:
            variant = RANGER_VARIANT_MINI_V3;
            break;
        default:
            break;
    }
    return variant;
}

}   // namespace

AgilexRangerDriver::AgilexRangerDriver() : AgilexRangerDriver( nullptr ) {}

AgilexRangerDriver::AgilexRangerDriver( std::unique_ptr<RangerRobotIfs> robot )
    : m_robot( std::move( robot ) )
{}

QCStatus_e AgilexRangerDriver::Initialize( DataTree &config, Logger &logger, std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;

    m_portName = config.Get<std::string>( "port_name", "can0" );
    std::string robotModel = config.Get<std::string>( "robot_model", "ranger" );
    m_motionMode = RangerKinematics::kMotionModeDualAckerman;
    m_lastNonzeroX = 1.0;

    // ranger_base_node refuses a port that is not a CAN interface.
    if ( std::string::npos == m_portName.find( "can" ) )
    {
        errors += "invalid port_name " + m_portName + ", it must be a CAN interface, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    // ranger_base_node falls back to ranger for any other name (and, by a bug, for
    // ranger_mini_v2 too); an unknown name is rejected here instead, so a typo does not drive a
    // Mini with the parameters of the large Ranger.
    if ( "ranger" == robotModel )
    {
        m_model = RANGER_MODEL_RANGER;
    }
    else if ( "ranger_mini_v1" == robotModel )
    {
        m_model = RANGER_MODEL_MINI_V1;
    }
    else if ( "ranger_mini_v2" == robotModel )
    {
        m_model = RANGER_MODEL_MINI_V2;
    }
    else if ( "ranger_mini_v3" == robotModel )
    {
        m_model = RANGER_MODEL_MINI_V3;
    }
    else
    {
        errors += "invalid robot_model " + robotModel +
                  ", expected ranger, ranger_mini_v1, ranger_mini_v2 or ranger_mini_v3, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }
    m_params = RangerGetRobotParams( m_model );

    if ( QC_STATUS_OK == status )
    {
        if ( nullptr == m_robot )
        {
            m_robot = CreateUgvRangerRobot( ToVariant( m_model ) );
        }
        if ( !m_robot->Connect( m_portName ) )
        {
            errors += "failed to connect to the CAN port " + m_portName + ", ";
            m_robot.reset();
            status = QC_STATUS_NO_RESOURCE;
        }
        else
        {
            m_robot->EnableCommandedMode();
            QC_LOGGER_LOG( logger, LOGGER_LEVEL_INFO, "INFO: agilex_ranger: %s on %s",
                           robotModel.c_str(), m_portName.c_str() );
        }
    }

    return status;
}

void AgilexRangerDriver::DeInitialize()
{
    // ugv_sdk closes the CAN interface when the robot is destroyed.
    m_robot.reset();
}

void AgilexRangerDriver::SendCommand( const QRB::Memory::Twist_t &cmdVel )
{
    if ( nullptr != m_robot )
    {
        RangerKinematics::MotionCommand_t cmd =
                RangerKinematics::ComputeMotionCommand( cmdVel, m_model, m_params, m_lastNonzeroX );
        m_motionMode = cmd.motionMode;
        m_robot->SetMotionMode( cmd.motionMode );
        m_robot->SetMotionCommand( cmd.linear, cmd.steer, cmd.angular );
    }
}

void AgilexRangerDriver::ResetOdometry()
{
    // As the first PublishStateToROS() of ranger_ros2, the next ReadState() only takes the
    // reference time.
    m_pose = { 0.0, 0.0, 0.0 };
    m_bFirstRead = true;
}

void AgilexRangerDriver::ReadState( uint64_t timestampNs, RobotBaseState_t &state )
{
    if ( nullptr == m_robot )
    {
        return;
    }
    const auto now = std::chrono::steady_clock::now();
    m_core = m_robot->GetCoreState();
    m_actuator = m_robot->GetActuatorState();
    RangerBmsState_t bms = m_robot->GetBmsState();

    // ranger_ros2 integrates and reports the odometry with the motion mode the robot was last
    // told or seen to be in, then takes the reported one: keep the former for this cycle.
    const uint8_t odomMotionMode = m_motionMode;
    m_motionMode = m_core.motionMode;

    // The odometry of ranger_ros2 UpdateOdometry(): the models of kinematics_model.hpp, RK4 in 10
    // steps, over the time since the last read; the first read only takes the reference time.
    if ( !m_bFirstRead )
    {
        const double dt = std::chrono::duration<double>( now - m_lastRead ).count();
        RangerKinematics::IntegrateOdometry( m_pose, odomMotionMode, m_core.linearVelocity,
                                             m_core.angularVelocity, m_core.steeringAngle, dt,
                                             m_params );
    }
    m_bFirstRead = false;
    m_lastRead = now;

    state.pose.position.x = m_pose.x;
    state.pose.position.y = m_pose.y;
    state.pose.position.z = 0.0;
    state.pose.orientation = RangerKinematics::QuaternionFromYaw( m_pose.theta );
    state.twist = RangerKinematics::ComputeOdometryTwist( odomMotionMode, m_core.linearVelocity,
                                                          m_core.angularVelocity,
                                                          m_core.steeringAngle, m_params );

    // The BatteryState of ranger_ros2: percentage is the raw state of charge in %, and present is
    // uint8 NaN, that is false.
    QRB::Memory::BatteryState_t &battery = state.battery;
    battery.voltage = bms.voltage;
    battery.temperature = bms.temperature;
    battery.current = bms.current;
    battery.percentage = bms.batterySoc;
    battery.charge = std::numeric_limits<float>::quiet_NaN();
    battery.capacity = std::numeric_limits<float>::quiet_NaN();
    battery.designCapacity = std::numeric_limits<float>::quiet_NaN();
    battery.powerSupplyStatus = QRB::Memory::QRB_POWER_SUPPLY_STATUS_UNKNOWN;
    battery.powerSupplyHealth = QRB::Memory::QRB_POWER_SUPPLY_HEALTH_UNKNOWN;
    battery.powerSupplyTechnology = QRB::Memory::QRB_POWER_SUPPLY_TECHNOLOGY_LION;
    battery.present = false;
    (void) timestampNs;   // the outputs are stamped by WriteExtraOutputs()
}

std::vector<std::string> AgilexRangerDriver::GetExtraOutputNames()
{
    return { "system_state", "motion_state", "actuator_state" };
}

std::vector<std::unique_ptr<QC::Memory::QCBufferDescriptorBase_t>>
AgilexRangerDriver::CreateExtraOutputBuffers()
{
    std::vector<std::unique_ptr<QC::Memory::QCBufferDescriptorBase_t>> buffers;
    buffers.push_back(
            std::make_unique<QRB::Memory::Vendor::Agilex::RangerSystemStateDescriptor_t>() );
    buffers.push_back(
            std::make_unique<QRB::Memory::Vendor::Agilex::RangerMotionStateDescriptor_t>() );
    buffers.push_back(
            std::make_unique<QRB::Memory::Vendor::Agilex::RangerActuatorStateArrayDescriptor_t>() );
    return buffers;
}

QCStatus_e AgilexRangerDriver::CheckExtraOutputs(
        const std::vector<std::reference_wrapper<QC::Memory::QCBufferDescriptorBase_t>> &buffers,
        std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;
    if ( 3 != buffers.size() )
    {
        errors += "agilex_ranger needs 3 extra output buffers, ";
        return QC_STATUS_INVALID_BUF;
    }
    if ( nullptr == dynamic_cast<QRB::Memory::Vendor::Agilex::RangerSystemStateDescriptor_t *>(
                            &buffers[0].get() ) )
    {
        errors += "the system_state buffer is not a RangerSystemStateDescriptor_t, ";
        status = QC_STATUS_INVALID_BUF;
    }
    if ( nullptr == dynamic_cast<QRB::Memory::Vendor::Agilex::RangerMotionStateDescriptor_t *>(
                            &buffers[1].get() ) )
    {
        errors += "the motion_state buffer is not a RangerMotionStateDescriptor_t, ";
        status = QC_STATUS_INVALID_BUF;
    }
    if ( nullptr ==
         dynamic_cast<QRB::Memory::Vendor::Agilex::RangerActuatorStateArrayDescriptor_t *>(
                 &buffers[2].get() ) )
    {
        errors += "the actuator_state buffer is not a RangerActuatorStateArrayDescriptor_t, ";
        status = QC_STATUS_INVALID_BUF;
    }
    return status;
}

void AgilexRangerDriver::WriteExtraOutputs(
        uint64_t timestampNs,
        const std::vector<std::reference_wrapper<QC::Memory::QCBufferDescriptorBase_t>> &buffers )
{
    // Checked by CheckExtraOutputs(): static_cast is safe.
    if ( 3 != buffers.size() )
    {
        return;
    }
    QRB::Memory::Vendor::Agilex::RangerSystemStateDescriptor_t &systemState =
            static_cast<QRB::Memory::Vendor::Agilex::RangerSystemStateDescriptor_t &>(
                    buffers[0].get() );
    QRB::Memory::Vendor::Agilex::RangerMotionStateDescriptor_t &motionState =
            static_cast<QRB::Memory::Vendor::Agilex::RangerMotionStateDescriptor_t &>(
                    buffers[1].get() );
    QRB::Memory::Vendor::Agilex::RangerActuatorStateArrayDescriptor_t &actuatorState =
            static_cast<QRB::Memory::Vendor::Agilex::RangerActuatorStateArrayDescriptor_t &>(
                    buffers[2].get() );

    // The state messages of ranger_ros2 leave header.frame_id empty.
    systemState.timestampNs = timestampNs;
    systemState.vehicleState = m_core.vehicleState;
    systemState.controlMode = m_core.controlMode;
    systemState.errorCode = m_core.errorCode;
    systemState.batteryVoltage = m_core.batteryVoltage;
    systemState.motionMode = m_core.motionMode;

    motionState.timestampNs = timestampNs;
    motionState.motionMode = m_core.motionMode;

    // ranger_ros2 fills all 8 entries from actuator 0 and the first steering angle and wheel
    // speed; here entry i is actuator i, and the steering angles and wheel speeds go to the 4
    // entries they belong to, as in the ROS 1 ranger_ros.
    actuatorState.timestampNs = timestampNs;
    actuatorState.stateCount = QRB::Memory::Vendor::Agilex::QRB_RANGER_ACTUATOR_NUM;
    for ( uint32_t i = 0; i < QRB::Memory::Vendor::Agilex::QRB_RANGER_ACTUATOR_NUM; i++ )
    {
        QRB::Memory::Vendor::Agilex::RangerActuatorState_t &out = actuatorState.states[i];
        out.id = i;
        out.driver.driverVoltage = m_actuator.ls[i].driverVoltage;
        out.driver.driverTemperature = m_actuator.ls[i].driverTemp;
        out.driver.motorTemperature = m_actuator.ls[i].motorTemp;
        out.driver.driverState = m_actuator.ls[i].driverState;
        out.motor.current = m_actuator.hs[i].current;
        out.motor.pulseCount = m_actuator.hs[i].pulseCount;
        out.motor.rpm = m_actuator.hs[i].rpm;
        out.motor.motorAngles = ( i < RANGER_WHEEL_NUM ) ? m_actuator.motorAngles[i] : 0.0f;
        out.motor.motorSpeeds = ( i < RANGER_WHEEL_NUM ) ? m_actuator.motorSpeeds[i] : 0.0f;
    }
}

}   // namespace Node
}   // namespace QC
