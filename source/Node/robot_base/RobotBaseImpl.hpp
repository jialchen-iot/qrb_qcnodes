// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file RobotBaseImpl.hpp
 * @brief The implementation of the RobotBase QCNode, private to the node.
 *
 * Threads: the velocity commands and the frame buffer returns run on the caller threads of
 * ProcessFrameDescriptor(), the state cycle on the node thread.
 * - m_driverMutex makes every driver call happen one at a time, which is what RobotBaseDriverIfs
 *   promises a driver, and guards the cmd_vel timeout state they share.
 * - m_poolMutex guards the frame buffer pool: which frame buffers are free, and which the
 *   application holds. It is never held across a driver call or the callback.
 */

#ifndef QRB_ROBOT_BASE_IMPL_HPP
#define QRB_ROBOT_BASE_IMPL_HPP

#include "QC/Node/RobotBase.hpp"

#include "QRB/Memory/Geometry/TFMessageDescriptor.hpp"
#include "QRB/Memory/Navigation/OdometryDescriptor.hpp"
#include "QRB/Memory/Sensor/BatteryStateDescriptor.hpp"

#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace QC
{
namespace Node
{

/** @brief The highest frame descriptor slot accepted: the node reports frames of max slot + 1. */
constexpr uint32_t kRobotBaseMaxSlot = 255;

/** @brief The names of the RobotBaseBuffer_e, in globalBufferIdMap and outputBuffers. */
extern const char *const kRobotBaseCommonNames[ROBOT_BASE_BUFFER_COMMON_MAX];
constexpr const char *kRobotBaseCmdVelName = "cmd_vel";

/** @brief The RobotBaseBuffer_e of @p name, or -1 for a name of the driver. */
int RobotBaseCommonIndex( const std::string &name );

class RobotBaseImpl
{
public:
    RobotBaseImpl( Logger &logger, RobotBaseMonitoring &monitor );
    ~RobotBaseImpl();

    RobotBaseImpl( const RobotBaseImpl & ) = delete;
    RobotBaseImpl &operator=( const RobotBaseImpl & ) = delete;

    /**
     * @brief Check and take the frame buffers of @p buffers, then initialize @p driver with the
     *        driver object of @p config.
     * @param[out] bufferInfo The buffers of the node and their slots, for the options.
     * @return The driver status, QC_STATUS_BAD_ARGUMENTS for a bad outputBuffers or
     *         globalBufferIdMap, or QC_STATUS_INVALID_BUF for a missing buffer or one of the wrong
     *         descriptor type.
     */
    QCStatus_e Initialize( const RobotBaseConfig_t &config, const QCNodeID_t &nodeId,
                           QCNodeEventCallBack_t callback,
                           std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers,
                           std::unique_ptr<RobotBaseDriverIfs> driver,
                           std::vector<RobotBaseConfig::BufferInfo_t> &bufferInfo,
                           std::string &errors );

    /**
     * @brief Start the state thread.
     * @param[out] threadId The id of the state thread, set before its first cycle.
     */
    QCStatus_e Start( std::atomic<std::thread::id> &threadId );
    QCStatus_e Stop();
    QCStatus_e DeInitialize();

    /**
     * @brief Pass the command and/or take back the frame buffer of @p frameDesc.
     * @param[in] bRunning Whether the node runs: a command is refused when it does not.
     */
    QCStatus_e ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frameDesc, bool bRunning );

private:
    /** @brief An output and its frame buffers. */
    typedef struct
    {
        std::string name;
        uint32_t globalBufferId;
        /** One per frame buffer, from QCNodeInit_t::buffers, owned by the application. */
        std::vector<QCBufferDescriptorBase_t *> buffers;
    } Output_t;

    /** @brief The typed outputs of one frame buffer, null for tf without publish_odom_tf. */
    typedef struct
    {
        QRB::Memory::OdometryDescriptor_t *pOdom;
        QRB::Memory::TFMessageDescriptor_t *pTf;
        QRB::Memory::BatteryStateDescriptor_t *pBattery;
        /** The extra outputs of the driver, in the order it lists them. */
        std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> extras;
    } FrameBuffer_t;

    QCStatus_e BindBuffers( std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers,
                            std::vector<RobotBaseConfig::BufferInfo_t> &bufferInfo,
                            std::string &errors );
    QCStatus_e BindFrameBuffer( uint32_t frame, std::string &errors );
    void ClearBuffers();

    /** @brief The frame buffer @p desc, an odom buffer, is the one of; UINT32_MAX for none. */
    uint32_t FindFrameBuffer( const QCBufferDescriptorBase_t &desc ) const;
    QCStatus_e ReleaseFrameBuffer( uint32_t frame );
    /** @brief Take a free frame buffer, UINT32_MAX for none. */
    uint32_t AcquireFrameBuffer();

    void ThreadMain();
    void Update();
    uint64_t StampNow() const;
    void CheckCmdVelTimeout( std::chrono::steady_clock::time_point now );

private:
    Logger &m_logger;
    RobotBaseMonitoring &m_monitor;
    RobotBaseConfig_t m_config;
    QCNodeID_t m_nodeId;
    QCNodeEventCallBack_t m_callback;

    // The driver, and the state its calls share, under m_driverMutex.
    std::mutex m_driverMutex;
    std::unique_ptr<RobotBaseDriverIfs> m_driver;
    std::chrono::steady_clock::time_point m_lastCmdVelTime;
    bool m_bCmdVelActive = false;
    RobotBaseState_t m_state;

    // The state thread.
    std::thread m_thread;
    std::mutex m_threadMutex;
    std::condition_variable m_threadCv;
    bool m_bStop = false;

    // The outputs and their frame buffers, set by Initialize(), constant until DeInitialize().
    std::vector<Output_t> m_outputs;
    std::vector<FrameBuffer_t> m_frames;
    uint32_t m_cmdVelSlot = 0;
    uint32_t m_odomSlot = 0; /**< The slot of the odom buffer, the ticket of a returned frame */
    uint32_t m_numSlots = 0;

    // The frame buffer pool, under m_poolMutex: m_free in the order they came back, m_held true
    // for each the application holds. Sized at Initialize(), so the cycle allocates nothing.
    std::mutex m_poolMutex;
    std::vector<uint32_t> m_free;
    std::vector<bool> m_held;

    // Written by the state thread only.
    std::unique_ptr<NodeFrameDescriptor> m_pFrame;
};

}   // namespace Node
}   // namespace QC

#endif   // QRB_ROBOT_BASE_IMPL_HPP
