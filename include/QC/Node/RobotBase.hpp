// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file RobotBase.hpp
 * @brief The RobotBase QCNode, a generic mobile robot base driver.
 *
 * The node takes velocity commands and reports the odometry and the robot state; the robot
 * itself is behind a RobotBaseDriverIfs (QC/Node/RobotBaseDriver.hpp) chosen by name in the
 * configuration. It is what the base drivers of ROS (e.g. ranger_base_node of ranger_ros2) do, as
 * a QCNode that does not depend on any robot SDK.
 *
 * Buffers. The node follows the QCNode buffer model (qcnode docs/buffer.md):
 * - The application allocates every output buffer and passes it in QCNodeInit_t::buffers.
 *   outputBuffers tells, for each output, the indices of its buffers there: N buffers per output,
 *   the same N for all. Buffer k of every output make up frame buffer k. The node allocates no
 *   output buffer of its own.
 * - globalBufferIdMap tells where each buffer sits in a frame descriptor: in the frames the node
 *   reports, and in the ones the application passes to ProcessFrameDescriptor().
 *
 * | Name          | Default slot | Descriptor                             | ROS 2 topic     |
 * | ------------- | ------------ | -------------------------------------- | --------------- |
 * | cmd_vel       | 0            | QRB::Memory::TwistDescriptor_t (input) | /cmd_vel        |
 * | odom          | 1            | QRB::Memory::OdometryDescriptor_t      | /odom           |
 * | tf            | 2            | QRB::Memory::TFMessageDescriptor_t     | /tf             |
 * | battery_state | 3            | QRB::Memory::BatteryStateDescriptor_t  | /battery_state  |
 * | (driver)      | 4, 5, ...    | what the driver writes                 | driver specific |
 *
 * - cmd_vel is an input: it takes no entry in outputBuffers.
 * - tf is an output only when publish_odom_tf is true; each of its buffers must hold one
 *   TransformStamped_t from offset, in a DMA buffer: a descriptor whose data is in pBuf, as a
 *   TFMessageDescriptor_t, is allocated from a DMA allocator, so another process or a device can
 *   read it. odom, battery_state and the descriptors of the drivers that hold their values in
 *   their own fields need none.
 * - The extra outputs of a driver take the slots after battery_state in the order the driver lists
 *   them, unless globalBufferIdMap names them; the driver checks their descriptor type.
 * - Initialize() returns QC_STATUS_INVALID_BUF for a missing buffer or one of the wrong type.
 *
 * Frame buffer life cycle, as the non-request mode of the QCNode Camera:
 * - From Start() to Stop(), a node thread runs at update_rate Hz. Each cycle reads the robot state
 *   and odometry from the driver, takes a free frame buffer, writes it and reports it through the
 *   QCNodeInit_t callback, status QC_STATUS_OK. tf is in the frame only when publish_odom_tf is
 *   true.
 * - The reported frame buffer then belongs to the application, which may hand it on to other
 *   threads with no copy. It returns it by passing its odom buffer, at the odom slot, to
 *   ProcessFrameDescriptor(): the odom buffer is the ticket of the whole frame buffer, and the
 *   other slots of that frame are not looked at. Only then does the node write it again.
 * - A cycle with no free frame buffer still reads the driver, so the odometry goes on, but reports
 *   nothing: monitoring noBufferCount counts it.
 * - Frame buffers held over Stop() stay with the application, and may be returned when the node
 *   is ready or running. DeInitialize() takes them all back.
 *
 * Velocity commands: ProcessFrameDescriptor() with a frame holding a cmd_vel descriptor passes the
 * command to the driver right away. When no command came for cmd_vel_timeout_ms, the node sends
 * one zero command, so the robot stops if its commander goes away; 0 disables this.
 *
 * One ProcessFrameDescriptor() may carry a command and a frame buffer to return, or either.
 * The callback may call ProcessFrameDescriptor(), but not Start(), Stop(), DeInitialize() or
 * Initialize(), which return QC_STATUS_BAD_STATE there. Every Start() resets the odometry of the
 * driver to the origin before the first cycle.
 *
 * Example static configuration, two frame buffers:
 * @code
 * { "static": { "name": "base0", "id": 0,
 *               "odom_frame": "odom", "base_frame": "base_link",
 *               "update_rate": 50, "publish_odom_tf": false,
 *               "driver": { "type": "agilex_ranger", "robot_model": "ranger_mini_v2" },
 *               "outputBuffers": [
 *                   { "name": "odom", "bufferIds": [ 0, 1 ] },
 *                   { "name": "battery_state", "bufferIds": [ 2, 3 ] },
 *                   { "name": "system_state", "bufferIds": [ 4, 5 ] },
 *                   { "name": "motion_state", "bufferIds": [ 6, 7 ] },
 *                   { "name": "actuator_state", "bufferIds": [ 8, 9 ] } ] } }
 * @endcode
 */

#ifndef QRB_QC_NODE_ROBOT_BASE_HPP
#define QRB_QC_NODE_ROBOT_BASE_HPP

#include "QC/Node/NodeBase.hpp"
#include "QC/Node/RobotBaseDriver.hpp"

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <thread>
#include <vector>

namespace QC
{
namespace Node
{

/** @brief The node type used to register the RobotBase node with QCNodeFactory. */
#define QC_NODE_TYPE_ROBOT_BASE QC_NODE_TYPE_CUSTOM_5

/** @brief The QCNode RobotBase version. */
#define QCNODE_ROBOT_BASE_VERSION_MAJOR 2U
#define QCNODE_ROBOT_BASE_VERSION_MINOR 0U
#define QCNODE_ROBOT_BASE_VERSION_PATCH 0U
#define QCNODE_ROBOT_BASE_VERSION                                                                  \
    ( ( QCNODE_ROBOT_BASE_VERSION_MAJOR << 16U ) | ( QCNODE_ROBOT_BASE_VERSION_MINOR << 8U ) |     \
      QCNODE_ROBOT_BASE_VERSION_PATCH )

/** @brief The most frame buffers outputBuffers may give each output. */
#define QCNODE_ROBOT_BASE_MAX_FRAME_BUFFERS 32U

/** @brief The default frame descriptor slots of the buffers every RobotBase node has. */
typedef enum
{
    ROBOT_BASE_BUFFER_CMD_VEL = 0,
    ROBOT_BASE_BUFFER_ODOM,
    ROBOT_BASE_BUFFER_TF,
    ROBOT_BASE_BUFFER_BATTERY_STATE,
    ROBOT_BASE_BUFFER_COMMON_MAX /**< The first default slot of the driver outputs */
} RobotBaseBuffer_e;

/** @brief One outputBuffers entry: the indices in QCNodeInit_t::buffers of an output. */
typedef struct
{
    std::string name;
    std::vector<uint32_t> bufferIds;
} RobotBaseOutputBuffers_t;

/** @brief The RobotBase node configuration. */
typedef struct RobotBaseConfig_s : public QCNodeConfigBase_t
{
    Logger_Level_e logLevel{ LOGGER_LEVEL_ERROR };
    std::string odomFrame{ "odom" };
    std::string baseFrame{ "base_link" };
    uint32_t updateRate{ 50 }; /**< State update rate (Hz) */
    bool publishOdomTf{ false };
    /** Stamp with CLOCK_REALTIME (stamp_clock "realtime", default) or CLOCK_MONOTONIC. */
    bool realtimeStamp{ true };
    uint32_t cmdVelTimeoutMs{ 0 }; /**< Send a zero command after this, 0 to disable */
    std::string driverType;        /**< driver.type */
    std::string driverConfig;      /**< The driver object, as JSON */
    /** The frame descriptor slot of each RobotBaseBuffer_e, from globalBufferIdMap. */
    uint32_t globalBufferIds[ROBOT_BASE_BUFFER_COMMON_MAX]{};
    /** globalBufferIdMap entries of names the node does not know, for the driver outputs. */
    std::vector<QCNodeBufferMapEntry_t> extraGlobalBufferIds;
    /** outputBuffers, checked against the outputs of the driver at Initialize(). */
    std::vector<RobotBaseOutputBuffers_t> outputBuffers;
} RobotBaseConfig_t;

/** @brief The RobotBase node monitoring data. */
typedef struct RobotBaseMonitor_s : public QCNodeMonitoringBase_t
{
    uint64_t cmdVelCount;    /**< Velocity commands processed */
    uint64_t cmdVelTimeouts; /**< Zero commands sent after cmd_vel_timeout_ms */
    uint64_t updateCount;    /**< State updates reported through the callback */
    uint64_t overrunCount;   /**< Update cycles that did not fit in 1 / update_rate */
    uint64_t noBufferCount;  /**< Update cycles not reported: every frame buffer was held */
    uint32_t connected;      /**< 1 while the driver is connected */
} RobotBaseMonitor_t;

class RobotBaseConfig final : public NodeConfigBase
{
public:
    explicit RobotBaseConfig( Logger &logger );
    ~RobotBaseConfig() = default;

    /**
     * @brief Verify and take a static configuration.
     * @return QC_STATUS_BAD_STATE for a static configuration once the node is initialized, as it
     *         is in use; QC_STATUS_UNSUPPORTED for a dynamic one, the node has no dynamic
     *         parameter.
     */
    QCStatus_e VerifyAndSet( const std::string config, std::string &errors ) override;

    /**
     * @brief The options document, as the QCNode Camera and Voxelization: version, config (a
     *        Draft 2020-12 JSON Schema of the configuration), buffers (inputs and outputs) and
     *        bufferIdMap (the frame descriptor slot of each). buffers and bufferIdMap are empty
     *        until Initialize() and again after DeInitialize().
     */
    QCStatus_e GetOptions( std::string &options ) override;
    const QCNodeConfigBase_t &Get() override;

    /** @brief A buffer of the node and its frame descriptor slot, as reported in the options. */
    typedef struct
    {
        std::string name;
        uint32_t globalBufferId;
        bool bInput;
        /** The tf buffers hold their transforms in pBuf, a DMA buffer, the others in themselves. */
        size_t payloadSize;
    } BufferInfo_t;

    /** @brief Called by the node once initialized: report @p buffers, refuse configurations. */
    void SetBuffers( const std::vector<BufferInfo_t> &buffers );

    /** @brief Called by the node on DeInitialize(): forget the buffers, accept a configuration. */
    void Reset();

private:
    QCStatus_e ParseStatic( DataTree &dt, RobotBaseConfig_t &cfg, std::string &errors );

private:
    RobotBaseConfig_t m_config;
    std::atomic<bool> m_bInUse{ false };
    std::mutex m_optionsMutex;
    std::vector<BufferInfo_t> m_buffers;
};

class RobotBaseMonitoring final : public QCNodeMonitoringIfs
{
public:
    explicit RobotBaseMonitoring( Logger &logger );
    ~RobotBaseMonitoring() = default;

    QCStatus_e VerifyAndSet( const std::string config, std::string &errors ) override;
    QCStatus_e GetOptions( std::string &options ) override;
    const QCNodeMonitoringBase_t &Get() override;
    uint32_t GetMaximalSize() override;
    uint32_t GetCurrentSize() override;
    QCStatus_e Place( void *ptr, uint32_t &size ) override;

    void Reset();
    void IncCmdVel() { m_cmdVelCount++; }
    void IncCmdVelTimeout() { m_cmdVelTimeouts++; }
    void IncUpdate() { m_updateCount++; }
    void IncOverrun() { m_overrunCount++; }
    void IncNoBuffer() { m_noBufferCount++; }
    void SetConnected( bool connected ) { m_connected = connected ? 1U : 0U; }

private:
    RobotBaseMonitor_t Snapshot() const;

private:
    // Lock-free, as the update cycle and the command path count.
    std::atomic<uint64_t> m_cmdVelCount{ 0 };
    std::atomic<uint64_t> m_cmdVelTimeouts{ 0 };
    std::atomic<uint64_t> m_updateCount{ 0 };
    std::atomic<uint64_t> m_overrunCount{ 0 };
    std::atomic<uint64_t> m_noBufferCount{ 0 };
    std::atomic<uint32_t> m_connected{ 0 };
    std::mutex m_snapshotMutex;   // Get() callers only
    RobotBaseMonitor_t m_snapshot;
    Logger &m_logger;
};

class RobotBaseImpl;

class RobotBase final : public NodeBase
{
public:
    RobotBase();
    ~RobotBase();

    RobotBase( const RobotBase & ) = delete;
    RobotBase &operator=( const RobotBase & ) = delete;
    RobotBase( RobotBase && ) = delete;
    RobotBase &operator=( RobotBase && ) = delete;

    QCStatus_e Initialize( QCNodeInit_t &config ) override;
    QCNodeConfigIfs &GetConfigurationIfs() override;
    QCNodeMonitoringIfs &GetMonitoringIfs() override;
    QCStatus_e Start() override;

    /**
     * @brief Pass a velocity command to the driver, and/or return a frame buffer.
     * @return QC_STATUS_OK; QC_STATUS_INVALID_BUF if the frame holds neither a command nor an
     *         odom buffer, or an odom buffer that is not one of the node's; QC_STATUS_ALREADY for
     *         a frame buffer the node holds already; QC_STATUS_BAD_STATE for a command when not
     *         running, or anything when not initialized.
     */
    QCStatus_e ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frameDesc ) override;
    QCStatus_e Stop() override;
    QCStatus_e DeInitialize() override;
    QCObjectState_e GetState() override;

    /**
     * @brief Initialize with @p driver instead of the one named by driver.type, for tests and for
     *        applications that build their driver themselves. driver.type is then not required.
     */
    QCStatus_e Initialize( QCNodeInit_t &config, std::unique_ptr<RobotBaseDriverIfs> driver );

private:
    QCStatus_e InitializeLocked( QCNodeInit_t &config, std::unique_ptr<RobotBaseDriverIfs> driver );
    bool InCallback() const;

private:
    RobotBaseConfig m_configIfs;
    RobotBaseMonitoring m_monitorIfs;
    std::unique_ptr<RobotBaseImpl> m_pImpl;
    std::atomic<QCObjectState_e> m_state;
    /** The state thread, the one of the callback, while it runs. */
    std::atomic<std::thread::id> m_stateThreadId;
    /** Serializes Initialize(), Start(), Stop() and DeInitialize(). */
    std::mutex m_lifecycleMutex;
    /** Held shared by ProcessFrameDescriptor(), exclusive by Stop() and DeInitialize(): no call is
     * in flight once they return, so DeInitialize() can release the driver and the buffers. */
    std::shared_mutex m_processMutex;
};

}   // namespace Node
}   // namespace QC

#endif   // QRB_QC_NODE_ROBOT_BASE_HPP
