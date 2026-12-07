// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_QC_NODE_LIDAR_IMPL_HPP
#define QRB_QC_NODE_LIDAR_IMPL_HPP

#include "ILidarDriver.hpp"
#include "QC/Node/Lidar.hpp"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace QC
{
namespace Node
{

/**
 * @brief Implementation shared by Lidar and LidarMonitoring.
 *
 * Threading: OnPacket(), OnDriverEvent() and OnImu() run on driver threads, every
 * other method on the caller's thread. The driver threads only fill the buffers: a
 * closed frame or an IMU sample is queued (m_queue) and the delivery thread, started by
 * Start() and joined by Stop(), invokes the event callback, one event at a time in
 * order, as livox_ros_driver2 publishes from its own threads. A slow callback thus never
 * holds up the driver. m_lock guards the slot pools, the open frame, the queue and the
 * frame and IMU counters. The callback is invoked without m_lock held, so a consumer may
 * hand the buffer straight back with ProcessFrameDescriptor() from inside it.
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
    /** @brief True on the delivery thread, i.e. inside the event callback. */
    bool InCallback() const;

    void GetMonitorData( LidarMonitor_t &data );

    /** @brief Feed one packet into the frame assembler; the driver packet callback. */
    void OnPacket( const Library::LidarPacket_t &packet );
    /** @brief The driver event callback. */
    void OnDriverEvent( Library::LidarDriverEvent_e event, const char *detail );
    /** @brief The driver IMU callback. */
    void OnImu( const Library::LidarImuSample_t &sample );

private:
    /** @brief One lidar output buffer; pDesc is pCustom or pCloud, as pointFormat. */
    typedef struct OutputSlot
    {
        QC::Memory::BufferDescriptor_t *pDesc;                      /**< caller owned buffer */
        QRB::Memory::Vendor::Livox::CustomMsgDescriptor_t *pCustom; /**< livox_custom, else null */
        QRB::Memory::PointCloudDescriptor_t *pCloud;                /**< livox, else null */
        uint32_t maxPoints; /**< points the buffer can hold */
        uint32_t numPoints; /**< points in the current frame */
        bool bFree;         /**< in m_freeSlots */
    } OutputSlot_t;

    typedef struct ImuSlot
    {
        QRB::Memory::ImuDescriptor_t *pImu; /**< caller owned output buffer */
        bool bFree;                         /**< in m_freeImuSlots */
    } ImuSlot_t;

    /** @brief A frame or IMU sample waiting for the delivery thread. */
    typedef struct Event
    {
        int32_t slotIdx; /**< in m_slots, or m_imuSlots when bImu */
        bool bImu;
    } Event_t;

    static constexpr int32_t NO_SLOT = -1;

    QCStatus_e RegisterBuffers( const LidarConfig_t &config,
                                std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers );
    QCStatus_e RegisterImuBuffers( const LidarConfig_t &config,
                                   std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers );
    /** @brief timestampNs of the point cloud and of ImuDescriptor_t. */
    uint64_t StampNs( uint64_t sensorTimestampNs, bool bTimeSynced ) const;
    /** @brief Clears the frame of a slot: no points, validSize 0. */
    void ResetFrame( OutputSlot_t &slot ) const;
    QCStatus_e ReturnCloudLocked( QCBufferDescriptorBase_t &bufDesc );
    QCStatus_e ReturnImuLocked( QCBufferDescriptorBase_t &bufDesc );
    void SetLayout( OutputSlot_t &slot ) const;
    void OpenFrame( uint64_t sensorTimestampNs, bool bTimeSynced );
    void AppendPoints( const Library::LidarPacket_t &packet );
    /** @brief Closes the open frame and queues it; true if a frame was queued. */
    bool CloseFrameLocked();
    /** @brief Queues the event of a filled slot for the delivery thread. */
    void EnqueueLocked( int32_t slotIdx, bool bImu );
    /** @brief Frees the slot of an event that will not be delivered, counted as dropped. */
    void DropEventLocked( const Event_t &event );
    /** @brief The delivery thread: pops the events and invokes the callback. */
    void DeliveryLoop();
    /** @brief Stops and joins the delivery thread, drops the events still queued. */
    void StopDelivery();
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
    uint32_t m_pointsSlot; /**< frame descriptor slot of the point cloud, globalBufferIdMap */
    uint32_t m_imuSlot;    /**< frame descriptor slot of the IMU sample, globalBufferIdMap */
    double m_imuAccelScale; /**< driver g to linear_acceleration units */

    std::mutex m_lock;
    std::vector<OutputSlot_t> m_slots;
    std::deque<int32_t> m_freeSlots;
    std::vector<ImuSlot_t> m_imuSlots; /**< fixed between Initialize() and DeInitialize() */
    std::deque<int32_t> m_freeImuSlots;

    // The events for the callback: a ring sized at Initialize() for every slot, so a push
    // never fails or allocates (each queued event holds one slot).
    std::condition_variable m_cv;
    std::vector<Event_t> m_queue;
    size_t m_queueHead;
    size_t m_queueCount;
    uint32_t m_eventsQueued; /**< queued, or in the callback */
    bool m_bStopDelivery;
    std::thread m_deliveryThread;
    std::atomic<std::thread::id> m_deliveryThreadId;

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
