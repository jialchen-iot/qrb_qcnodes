// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file RangerParams.hpp
 * @brief The robot models and kinematic parameters of the agilex_ranger driver.
 */

#ifndef QRB_RANGER_PARAMS_HPP
#define QRB_RANGER_PARAMS_HPP

namespace QC
{
namespace Node
{

/** @brief The robot models, the robot_model parameter of ranger_ros2. */
typedef enum
{
    RANGER_MODEL_RANGER = 0, /**< "ranger", the default */
    RANGER_MODEL_MINI_V1,    /**< "ranger_mini_v1" */
    RANGER_MODEL_MINI_V2,    /**< "ranger_mini_v2" */
    RANGER_MODEL_MINI_V3     /**< "ranger_mini_v3" */
} RangerModel_e;

/** @brief The kinematic parameters of a robot model, the RobotParams of ranger_ros2. */
typedef struct
{
    double track;                  /**< Left to right wheel distance (m) */
    double wheelbase;              /**< Front to rear wheel distance (m) */
    double maxLinearSpeed;         /**< m/s */
    double maxAngularSpeed;        /**< rad/s */
    double maxSpeedCmd;            /**< rad/s */
    double maxSteerAngleCentral;   /**< rad */
    double maxSteerAngleParallel;  /**< rad */
    double maxSteerAngleAckermann; /**< rad */
    double maxRoundAngle;          /**< rad */
    double minTurnRadius;          /**< m */
} RangerRobotParams_t;

/** @brief The kinematic parameters of @p model, as in ranger_ros2 ranger_params.hpp. */
const RangerRobotParams_t &RangerGetRobotParams( RangerModel_e model );

}   // namespace Node
}   // namespace QC

#endif   // QRB_RANGER_PARAMS_HPP
