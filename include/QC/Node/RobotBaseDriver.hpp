// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file RobotBaseDriver.hpp
 * @brief The driver interface of the RobotBase QCNode.
 *
 * The RobotBase node (QC/Node/RobotBase.hpp) does what every mobile base driver does: take
 * velocity commands, and report odometry, the odom to base transform and the battery state at a
 * fixed rate. Everything that depends on the robot is behind a RobotBaseDriverIfs: how a velocity
 * command becomes motor commands, how the robot is reached (CAN, serial, Ethernet, a vendor SDK),
 * and the odometry itself, which the driver integrates or takes from the robot firmware.
 *
 * A driver registers itself by name with RobotBaseDriverRegistrar, and the node creates the one
 * named in its configuration:
 * @code
 * { "static": { "name": "base0", "id": 0,
 *               "driver": { "type": "agilex_ranger", "port_name": "can0",
 *                           "robot_model": "ranger_mini_v2" } } }
 * @endcode
 * The node passes the whole "driver" object to the driver, which reads its own parameters.
 *
 * The node depends on no driver: a driver is a separate library that registers itself at
 * static-initialization time, so drivers can be added or left out of a build freely.
 *
 * Threading: Initialize() and DeInitialize() run alone. Between them, SendCommand() runs on the
 * caller thread of ProcessFrameDescriptor(), and ResetOdometry(), ReadState() and
 * WriteExtraOutputs() on the node state thread, never two at a time: the node serializes them, so a
 * driver needs no lock of its own for the calls of the node.
 *
 * Buffers: the extra outputs of a driver (vendor status messages, ...) are buffers of the
 * application, as every output of the node. The application gives N buffers per output in
 * QCNodeInit_t::buffers; the node checks each set with CheckExtraOutputs() at Initialize(), and
 * passes the set of the frame it reports to WriteExtraOutputs() in each cycle. A driver keeps no
 * pointer to these buffers.
 */

#ifndef QRB_QC_NODE_ROBOT_BASE_DRIVER_HPP
#define QRB_QC_NODE_ROBOT_BASE_DRIVER_HPP

#include "QC/Common/DataTree.hpp"
#include "QC/Common/Types.hpp"
#include "QC/Infras/Log/Logger.hpp"
#include "QC/Infras/Memory/Ifs/QCBufferDescriptorBase.hpp"
#include "QRB/Memory/Common/Types.hpp"
#include "QRB/Memory/Sensor/BatteryStateDescriptor.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace QC
{
namespace Node
{

/** @brief The state a driver reads from the robot once per cycle. */
typedef struct RobotBaseState
{
    /**
     * Pose of the base frame in the odom frame, the odometry pose and the odom to base transform.
     * The driver integrates it from the wheel feedback, or takes it from the robot when the
     * firmware computes the odometry.
     */
    QRB::Memory::Pose_t pose;

    /** Velocity of the base in the base frame, the odometry twist. */
    QRB::Memory::Twist_t twist;

    /** The battery, reported on battery_state every cycle. */
    QRB::Memory::BatteryState_t battery;
} RobotBaseState_t;

/** @brief A mobile robot base, as seen by the RobotBase node. */
class RobotBaseDriverIfs
{
public:
    virtual ~RobotBaseDriverIfs() = default;

    /**
     * @brief Read the driver parameters and connect to the robot.
     * @param[in] config The "driver" object of the node configuration.
     * @param[in] logger The node logger.
     * @param[out] errors Readable errors, for a configuration the driver rejects.
     * @return QC_STATUS_BAD_ARGUMENTS for a bad configuration, QC_STATUS_NO_RESOURCE if the robot
     *         cannot be reached, QC_STATUS_OK once connected and ready for commands.
     */
    virtual QCStatus_e Initialize( DataTree &config, Logger &logger, std::string &errors ) = 0;

    /** @brief Disconnect from the robot. */
    virtual void DeInitialize() = 0;

    /**
     * @brief Turn one velocity command in the base frame into commands to the robot, and send
     *        them.
     */
    virtual void SendCommand( const QRB::Memory::Twist_t &cmdVel ) = 0;

    /**
     * @brief Restart the odometry: the pose goes back to the origin.
     *
     * Called on every Start(), before the first ReadState(), so that the odometry of a run starts
     * at the origin and a stopped period is not integrated as one long step. A driver that takes
     * the pose from the robot firmware resets it there, or keeps the firmware pose as is.
     */
    virtual void ResetOdometry() = 0;

    /**
     * @brief Read the latest robot feedback, once per cycle: update the odometry and fill
     *        @p state. The extra outputs are written by WriteExtraOutputs(), right after.
     *
     * @param[in] timestampNs The timestamp of the cycle, the one of every output the node reports.
     * @param[out] state Value-initialized by the node before each call: pose at the origin, twist
     *             at zero, battery with no measurement (NaN, voltage 0).
     */
    virtual void ReadState( uint64_t timestampNs, RobotBaseState_t &state ) = 0;

    /**
     * @brief The names of the outputs of the driver besides odom, tf and battery_state, e.g. vendor
     *        status messages.
     *
     * Each name is an outputBuffers and a globalBufferIdMap name. Called before Initialize(), and
     * by RobotBaseConfig::GetOptions() on a driver that is never initialized, so the names must not
     * depend on the configuration or the connection to the robot.
     */
    virtual std::vector<std::string> GetExtraOutputNames() { return {}; }

    /**
     * @brief Create one set of empty descriptors for the extra outputs, one per name of
     *        GetExtraOutputNames(), in the same order, for an application that does not know the
     *        descriptor types of the driver (a generic host). Call it once per frame buffer.
     *
     * The application owns what it gets and passes it in QCNodeInit_t::buffers; it may as well
     * allocate the descriptors itself, or take them from a buffer pool. Does not need
     * Initialize().
     */
    virtual std::vector<std::unique_ptr<QC::Memory::QCBufferDescriptorBase_t>>
    CreateExtraOutputBuffers()
    {
        return {};
    }

    /**
     * @brief Check one set of extra output buffers, before Initialize(), so that a wrong buffer is
     *        refused before the robot is reached. Called once per frame buffer.
     *
     * @param[in] buffers One buffer per name of GetExtraOutputNames(), in the same order.
     * @param[out] errors Readable errors, for a buffer of the wrong descriptor type.
     * @return QC_STATUS_OK, or QC_STATUS_INVALID_BUF if a buffer is not of the descriptor type the
     *         driver writes, or cannot hold what it writes.
     */
    virtual QCStatus_e CheckExtraOutputs(
            const std::vector<std::reference_wrapper<QC::Memory::QCBufferDescriptorBase_t>>
                    &buffers,
            std::string &errors )
    {
        (void) buffers;
        (void) errors;
        return QC_STATUS_OK;
    }

    /**
     * @brief Write the extra outputs of the frame the node reports in this cycle, right after
     *        ReadState() and from the state it read.
     *
     * @param[in] timestampNs The timestamp of the cycle, the one ReadState() got; the driver stamps
     *            the buffers with it.
     * @param[in] buffers The set of the frame, as checked by CheckExtraOutputs(). The node owns
     *            them for the length of the call only: the driver keeps no pointer to them.
     *
     * Not called in a cycle without a frame, when the application holds every frame buffer.
     */
    virtual void WriteExtraOutputs(
            uint64_t timestampNs,
            const std::vector<std::reference_wrapper<QC::Memory::QCBufferDescriptorBase_t>>
                    &buffers )
    {
        (void) timestampNs;
        (void) buffers;
    }
};

typedef std::unique_ptr<RobotBaseDriverIfs> ( *RobotBaseDriver_CreateFunction_t )();

/**
 * @brief Register a driver under @p type, the "driver.type" of the node configuration.
 * @return false if @p type is already registered.
 */
bool RegisterRobotBaseDriver( const std::string &type, RobotBaseDriver_CreateFunction_t createFnc );

/** @brief Create the driver registered under @p type, or nullptr. */
std::unique_ptr<RobotBaseDriverIfs> CreateRobotBaseDriver( const std::string &type );

/** @brief The registered driver types. */
std::vector<std::string> GetRobotBaseDriverTypes();

/** @brief Registers DriverClass under a type at static-initialization time. */
template<typename DriverClass>
class RobotBaseDriverRegistrar final
{
public:
    explicit RobotBaseDriverRegistrar( const char *type ) noexcept
    {
        (void) RegisterRobotBaseDriver( type, []() -> std::unique_ptr<RobotBaseDriverIfs> {
            return std::make_unique<DriverClass>();
        } );
    }
    RobotBaseDriverRegistrar( const RobotBaseDriverRegistrar & ) = delete;
    RobotBaseDriverRegistrar &operator=( const RobotBaseDriverRegistrar & ) = delete;
};

}   // namespace Node
}   // namespace QC

#endif   // QRB_QC_NODE_ROBOT_BASE_DRIVER_HPP
