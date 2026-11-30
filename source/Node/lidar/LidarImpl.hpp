// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_QC_NODE_LIDAR_IMPL_HPP
#define QRB_QC_NODE_LIDAR_IMPL_HPP

#include "ILidarDriver.hpp"
#include "QC/Node/Lidar.hpp"

#include <atomic>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <vector>

namespace QC
{
namespace Node
{

/**
 * @brief Implementation shared by Lidar and LidarMonitoring.
 *
 * Threading: OnPacket(), OnDriverEvent() and OnImu() run on driver threads, every
 * other method on the caller's thread. m_lock guards the slot pools, the open
 * frame and the frame and IMU counters. The event callback is always invoked without
 * m_lock held, so a consumer may hand the buffer straight back with
 * ProcessFrameDescriptor() from inside it.
 */
class LidarImpl
{
public:
    LidarImpl( QCNodeID_t &nodeId, Logger &logger, Lidar::DriverFactory_t factory );
    ~LidarImpl();

    LidarImpl( const LidarImpl & ) = delete;
    LidarImpl &operator=( const LidarImpl & ) = delete;

    QCStatus_e Initialize( const LidarConfig_t &config, QCNodeEventCallBack_t callback,
                           std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers );
    QCStatus_e Start();
    QCStatus_e ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frameDesc );
    QCStatus_e Stop();
    QCStatus_e DeInitialize();
    QCObjectState_e GetState() const { return m_state.load(); }

    void GetMonitorData( LidarMonitor_t &data );

    /** @brief Feed one packet into the frame assembler; the driver packet callback. */
    void OnPacket( const Library::LidarPacket_t &packet );
    /** @brief The driver event callback. */
    void OnDriverEvent( Library::LidarDriverEvent_e event, const char *detail );
    /** @brief The driver IMU callback. */
    void OnImu( const Library::LidarImuSample_t &sample );

private:
    typedef struct OutputSlot
    {
        QRB::Memory::PointCloudDescriptor_t *pCloud; /**< caller owned output buffer */
        uint32_t maxPoints;                          /**< points the buffer can hold */
        uint32_t numPoints;                          /**< points in the current frame */
        bool bFree;                                  /**< in m_freeSlots */
    } OutputSlot_t;

    typedef struct ImuSlot
    {
        QRB::Memory::ImuDescriptor_t *pImu; /**< caller owned output buffer */
        bool bFree;                         /**< in m_freeImuSlots */
    } ImuSlot_t;

    static constexpr int32_t NO_SLOT = -1;

    QCStatus_e RegisterBuffers( const LidarConfig_t &config,
                                std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers );
    QCStatus_e RegisterImuBuffers( const LidarConfig_t &config,
                                   std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers );
    /** @brief PointCloudDescriptor_t::timestampNs and ImuDescriptor_t::timestampNs. */
    uint64_t StampNs( uint64_t sensorTimestampNs, bool bTimeSynced ) const;
    QCStatus_e ReturnCloudLocked( QCBufferDescriptorBase_t &bufDesc );
    QCStatus_e ReturnImuLocked( QCBufferDescriptorBase_t &bufDesc );
    void PublishImu( int32_t slotIdx );
    void SetLayout( QRB::Memory::PointCloudDescriptor_t &cloud ) const;
    void OpenFrame( uint64_t sensorTimestampNs, bool bTimeSynced );
    void AppendPoints( const Library::LidarPacket_t &packet );
    void CloseFrame( std::vector<int32_t> &ready );
    void Publish( int32_t slotIdx );
    void ReleaseSlotLocked( int32_t slotIdx );
    void DiscardOpenFrameLocked();
    void ReleaseDriver();

private:
    QCNodeID_t &m_nodeId;
    Logger &m_logger;
    Lidar::DriverFactory_t m_factory;
    std::unique_ptr<Library::ILidarDriver> m_pDriver;
    std::atomic<QCObjectState_e> m_state;

    // Settings, fixed between Initialize() and DeInitialize().
    QCNodeEventCallBack_t m_callback;
    QCLidarFrameMode_e m_frameMode;
    QCLidarPointFormat_e m_pointFormat;
    QCLidarTimestampSource_e m_timestampSource;
    uint32_t m_pointStep;
    uint64_t m_frameIntervalNs;
    bool m_bFilterZeroPoints;
    std::string m_frameId;
    std::string m_imuFrameId;
    double m_imuAccelScale; /**< driver g to linear_acceleration units */

    std::mutex m_lock;
    std::vector<OutputSlot_t> m_slots;
    std::deque<int32_t> m_freeSlots;
    std::vector<ImuSlot_t> m_imuSlots; /**< fixed between Initialize() and DeInitialize() */
    std::deque<int32_t> m_freeImuSlots;

    // The frame currently being assembled.
    bool m_bFrameOpen;
    int32_t m_curSlot;       /**< NO_SLOT while the open frame is being dropped */
    uint64_t m_frameStartNs; /**< sensor time of the first point */

    uint64_t m_packetsReceived;
    uint64_t m_framesPublished;
    uint64_t m_framesDropped;
    uint64_t m_pointsDropped;
    std::atomic<uint32_t> m_deviceState;
    std::atomic<uint32_t> m_deviceConfigErrors;
    std::atomic<uint64_t> m_imuSamplesReceived;
    uint64_t m_imuSamplesPublished;
    uint64_t m_imuSamplesDropped;
};

}   // namespace Node
}   // namespace QC

#endif   // QRB_QC_NODE_LIDAR_IMPL_HPP
