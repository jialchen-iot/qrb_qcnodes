// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_AGILEX_RANGER_DRIVER_HPP
#define QRB_AGILEX_RANGER_DRIVER_HPP

#include "QC/Node/RobotBaseDriver.hpp"
#include "RangerKinematics.hpp"
#include "RangerParams.hpp"
#include "RangerRobotIfs.hpp"

#include "QRB/Memory/Vendor/Agilex/ActuatorStateArrayDescriptor.hpp"
#include "QRB/Memory/Vendor/Agilex/MotionStateDescriptor.hpp"
#include "QRB/Memory/Vendor/Agilex/SystemStateDescriptor.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <vector>

namespace QC
{
namespace Node
{

/** @brief The agilex_ranger driver, see AgilexRangerDriver.cpp. */
class AgilexRangerDriver final : public RobotBaseDriverIfs
{
public:
    /** @brief A driver that creates its ugv_sdk robot in Initialize(). */
    AgilexRangerDriver();

    /** @brief A driver on @p robot instead of ugv_sdk, for tests. */
    explicit AgilexRangerDriver( std::unique_ptr<libs::RangerIface::RangerRobotIfs> robot );

    ~AgilexRangerDriver() override = default;

    QCStatus_e Initialize( DataTree &config, Logger &logger, std::string &errors ) override;
    void DeInitialize() override;
    void SendCommand( const QRB::Memory::Twist_t &cmdVel ) override;
    void ResetOdometry() override;
    void ReadState( uint64_t timestampNs, RobotBaseState_t &state ) override;
    std::vector<std::string> GetExtraOutputNames() override;
    std::vector<std::unique_ptr<QC::Memory::QCBufferDescriptorBase_t>>
    CreateExtraOutputBuffers() override;
    QCStatus_e CheckExtraOutputs(
            const std::vector<std::reference_wrapper<QC::Memory::QCBufferDescriptorBase_t>>
                    &buffers,
            std::string &errors ) override;
    void WriteExtraOutputs(
            uint64_t timestampNs,
            const std::vector<std::reference_wrapper<QC::Memory::QCBufferDescriptorBase_t>>
                    &buffers ) override;

    RangerModel_e GetModel() const { return m_model; }

private:
    std::unique_ptr<libs::RangerIface::RangerRobotIfs> m_robot;
    std::string m_portName;
    RangerModel_e m_model = RANGER_MODEL_RANGER;
    RangerRobotParams_t m_params{};

    uint8_t m_motionMode = RangerKinematics::kMotionModeDualAckerman;
    double m_lastNonzeroX = 1.0;

    // The odometry, integrated by the driver from the feedback velocity.
    RangerKinematics::Pose2_t m_pose = { 0.0, 0.0, 0.0 };
    bool m_bFirstRead = true;
    std::chrono::steady_clock::time_point m_lastRead;

    libs::RangerIface::RangerCoreState_t m_core{};
    // The state of the last ReadState(), written to the ranger_msgs outputs by WriteExtraOutputs().
    libs::RangerIface::RangerActuatorState_t m_actuator{};
};

}   // namespace Node
}   // namespace QC

#endif   // QRB_AGILEX_RANGER_DRIVER_HPP
