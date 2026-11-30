// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file RangerRobotIfs.hpp
 * @brief The interface the Ranger QCNode drives an AgileX Ranger robot base through.
 *
 * It keeps the node independent of the AgileX ugv_sdk: the node only sees the plain types below,
 * CreateUgvRangerRobot() is the one implementation backed by ugv_sdk, and the unit tests replace
 * it with a mock. The methods match the ones of westonrobot::RangerRobot that ranger_ros2 uses,
 * the values are in SI units as in ugv_sdk.
 */

#ifndef QRB_RANGER_ROBOT_IFS_HPP
#define QRB_RANGER_ROBOT_IFS_HPP

#include <cstdint>
#include <memory>
#include <string>

namespace QC
{
namespace libs
{
namespace RangerIface
{

/** @brief The robot variants, as westonrobot::RangerRobot::Variant. */
typedef enum
{
    RANGER_VARIANT_RANGER = 0,
    RANGER_VARIANT_MINI_V1,
    RANGER_VARIANT_MINI_V2,
    RANGER_VARIANT_MINI_V3
} RangerVariant_e;

/** @brief Number of actuators of a Ranger. */
static constexpr uint32_t RANGER_ACTUATOR_NUM = 8U;

/** @brief Number of steering and of driving motors of a Ranger. */
static constexpr uint32_t RANGER_WHEEL_NUM = 4U;

/** @brief The core state, from westonrobot::RangerCoreState. */
typedef struct
{
    uint8_t vehicleState;  /**< system_state.vehicle_state */
    uint8_t controlMode;   /**< system_state.control_mode */
    uint16_t errorCode;    /**< system_state.error_code */
    float batteryVoltage;  /**< system_state.battery_voltage (V) */
    float linearVelocity;  /**< motion_state.linear_velocity (m/s) */
    float angularVelocity; /**< motion_state.angular_velocity (rad/s) */
    float lateralVelocity; /**< motion_state.lateral_velocity (m/s) */
    float steeringAngle;   /**< motion_state.steering_angle (rad) */
    uint8_t motionMode;    /**< motion_mode_state.motion_mode */
} RangerCoreState_t;

/** @brief The high speed state of one actuator, from westonrobot::ActuatorHSStateMessage. */
typedef struct
{
    int16_t rpm;
    float current;
    int32_t pulseCount;
} RangerActuatorHsState_t;

/** @brief The low speed state of one actuator, from westonrobot::ActuatorLSStateMessage. */
typedef struct
{
    float driverVoltage;
    float driverTemp;
    float motorTemp;
    uint8_t driverState;
} RangerActuatorLsState_t;

/** @brief The actuator state, from westonrobot::RangerActuatorState. */
typedef struct
{
    float motorAngles[RANGER_WHEEL_NUM]; /**< motor_angles.angle_5 .. angle_8 (rad) */
    float motorSpeeds[RANGER_WHEEL_NUM]; /**< motor_speeds.speed_1 .. speed_4 (m/s) */
    RangerActuatorHsState_t hs[RANGER_ACTUATOR_NUM];
    RangerActuatorLsState_t ls[RANGER_ACTUATOR_NUM];
} RangerActuatorState_t;

/** @brief The battery state, from westonrobot::RangerCommonSensorState::bms_basic_state. */
typedef struct
{
    uint8_t batterySoc; /**< State of charge (%) */
    uint8_t batterySoh; /**< State of health (%) */
    float voltage;      /**< V */
    float current;      /**< A */
    float temperature;  /**< degC */
} RangerBmsState_t;

/**
 * @brief A Ranger robot base.
 *
 * The state getters return the latest feedback received from the robot, all zero before any.
 * The methods may be called from different threads.
 */
class RangerRobotIfs
{
public:
    virtual ~RangerRobotIfs() = default;

    /** @brief Open the CAN interface @p canName, e.g. "can0". */
    virtual bool Connect( const std::string &canName ) = 0;

    /** @brief Switch the robot to CAN command mode. */
    virtual void EnableCommandedMode() = 0;

    /** @brief Request a motion mode, a ranger_msgs/MotionState MOTION_MODE_* value. */
    virtual void SetMotionMode( uint8_t mode ) = 0;

    /** @brief Send one motion command. */
    virtual void SetMotionCommand( double linearVel, double steerAngle, double angularVel ) = 0;

    virtual RangerCoreState_t GetCoreState() = 0;
    virtual RangerActuatorState_t GetActuatorState() = 0;
    virtual RangerBmsState_t GetBmsState() = 0;
};

/**
 * @brief Create a Ranger robot base of @p variant backed by the AgileX ugv_sdk.
 * @return The robot, not connected yet.
 */
std::unique_ptr<RangerRobotIfs> CreateUgvRangerRobot( RangerVariant_e variant );

}   // namespace RangerIface
}   // namespace libs
}   // namespace QC

#endif   // QRB_RANGER_ROBOT_IFS_HPP
