// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "RangerParams.hpp"

namespace QC
{
namespace Node
{

namespace
{


// The parameters of ranger_ros2 ranger_base/include/ranger_base/ranger_params.hpp.
const RangerRobotParams_t kRangerParams = {
        0.56,         // track
        0.90,         // wheelbase
        2.7,          // maxLinearSpeed
        0.7853,       // maxAngularSpeed
        10.0,         // maxSpeedCmd
        0.6981,       // maxSteerAngleCentral
        1.570,        // maxSteerAngleParallel
        0.6981,       // maxSteerAngleAckermann
        1.0057,       // maxRoundAngle
        0.810330349   // minTurnRadius
};

const RangerRobotParams_t kRangerMiniV1Params = {
        0.36,       // track
        0.36,       // wheelbase
        1.5,        // maxLinearSpeed
        0.3,        // maxAngularSpeed
        5.0,        // maxSpeedCmd
        0.4280,     // maxSteerAngleCentral
        0.6981,     // maxSteerAngleParallel
        0.6981,     // maxSteerAngleAckermann
        0.935671,   // maxRoundAngle
        0.536       // minTurnRadius
};

const RangerRobotParams_t kRangerMiniV2Params = {
        0.370,      // track
        0.494,      // wheelbase
        1.5,        // maxLinearSpeed
        4.8,        // maxAngularSpeed
        10.0,       // maxSpeedCmd
        0.4782,     // maxSteerAngleCentral
        1.570,      // maxSteerAngleParallel
        0.6981,     // maxSteerAngleAckermann
        0.935671,   // maxRoundAngle
        0.4764      // minTurnRadius
};

const RangerRobotParams_t kRangerMiniV3Params = {
        0.370,      // track
        0.494,      // wheelbase
        1.5,        // maxLinearSpeed
        4.8,        // maxAngularSpeed
        10.0,       // maxSpeedCmd
        0.4782,     // maxSteerAngleCentral
        1.570,      // maxSteerAngleParallel
        0.6981,     // maxSteerAngleAckermann
        0.935671,   // maxRoundAngle
        0.47644     // minTurnRadius
};

}   // namespace

const RangerRobotParams_t &RangerGetRobotParams( RangerModel_e model )
{
    const RangerRobotParams_t *pParams = &kRangerParams;
    switch ( model )
    {
        case RANGER_MODEL_MINI_V1:
            pParams = &kRangerMiniV1Params;
            break;
        case RANGER_MODEL_MINI_V2:
            pParams = &kRangerMiniV2Params;
            break;
        case RANGER_MODEL_MINI_V3:
            pParams = &kRangerMiniV3Params;
            break;
        default:
            break;
    }
    return *pParams;
}


}   // namespace Node
}   // namespace QC
