// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_QC_NODE_IMU_IMPL_HPP
#define QRB_QC_NODE_IMU_IMPL_HPP

#include "QC/Node/Imu.hpp"
#include "XsensIface.hpp"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace QC
{
namespace Node
{

/**
 * @brief The IMU node implementation.
 *
 * Threading model:
 *  - Initialize/Start/Stop/DeInitialize are called by the application thread.
 *  - The sensor calls OnPacket() from a thread of its own, one packet at a time. OnPacket() numbers
 *    and stamps the packet and queues it, it never calls the application: a slow callback must not
 *    hold back the sensor, which would overflow its serial buffer.
 *  - The delivery thread takes the samples from the queue, in order, and calls the application
 *    callback, so the callback is called by one thread at a time. It also counts the periods of
 *    timeoutMs without any sample.
 *  - ReleaseFrame (ProcessFrameDescriptor) can be called from any thread, including from inside
 *    the callback.
 *
 * m_queueLock protects the queue and m_bRunning. It is never held while the sensor is stopped:
 * stopping the sensor waits for the OnPacket() in flight, which takes m_queueLock.
 */
class ImuImpl
{
public:
    ImuImpl( QCNodeID_t &nodeId, Logger &logger, ImuMonitoring &monitor );
    ~ImuImpl();

    ImuImpl( const ImuImpl & ) = delete;
    ImuImpl &operator=( const ImuImpl & ) = delete;

    QCStatus_e Initialize( const ImuConfig_t &config, QCNodeEventCallBack_t callback,
                           std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers );
    QCStatus_e Start();
    QCStatus_e ReleaseFrame( QCFrameDescriptorNodeIfs &frameDesc );
    QCStatus_e Stop();
    QCStatus_e DeInitialize();
    QCObjectState_e GetState() const { return m_state; }

private:
    /** @brief One sample in the queue: the packet, with the time and the number it got. */
    struct Sample
    {
        libs::XsensIface::XsensPacket_t packet;
        uint64_t timestampNs = 0;
        uint64_t id = 0;
    };

    QCStatus_e OpenSensor();
    void OnPacket( const libs::XsensIface::XsensPacket_t &packet );
    void OnSensorError( const std::string &text );
    uint64_t NumberOf( const libs::XsensIface::XsensPacket_t &packet );
    uint64_t StampNs( const libs::XsensIface::XsensPacket_t &packet );
    int64_t UtcBaseNs( const libs::XsensIface::XsensPacket_t &packet );
    int64_t SampleTimeBaseNs( const libs::XsensIface::XsensPacket_t &packet );
    void Fill( QRB::Memory::ImuDescriptor_t &imu, const Sample &sample ) const;
    void Deliver( QRB::Memory::ImuDescriptor_t &imu );
    void DeliveryMain();
    void StartRun();
    QCStatus_e StopStreaming();
    void Reset();

private:
    QCNodeID_t &m_nodeId;
    Logger &m_logger;
    ImuMonitoring &m_monitor;

    ImuConfig_t m_config;
    QCNodeEventCallBack_t m_callback;
    std::atomic<QCObjectState_e> m_state{ QC_OBJECT_STATE_INITIAL };

    std::unique_ptr<libs::XsensIface::XsensDevice> m_pDevice;
    bool m_bDeviceStarted = false;

    /* The packets are accepted from Start() until the sensor is stopped. */
    std::atomic<bool> m_bAccepting{ false };

    /* The state of a run: touched by OnPacket() only, which the sensor calls from one thread at a
     * time, and by StartRun() before the sensor runs. */
    uint64_t m_received = 0;     /* samples numbered by the node, for a sensor with no counter */
    bool m_bHaveCounter = false; /* the packet counter of the sensor, continued over its wrap */
    uint16_t m_prevCounter = 0;
    uint64_t m_counterCount = 0;
    bool m_bTimeBaseDecided = false; /* the time base, decided with the first sample */
    bool m_bUtcBase = false;
    bool m_bHaveAnchor = false; /* UTC base: the last UTC time, and the sample time with it */
    int64_t m_anchorUtcNs = 0;
    uint64_t m_anchorSampleTime = 0;
    bool m_bHaveChain = false; /* sample time base: the host time of the first sample */
    int64_t m_chainHostNs = 0;
    uint64_t m_chainFirstSampleTime = 0;

    /* The sensor can report an error with every packet: log one a second. */
    std::atomic<int64_t> m_lastErrorLogNs{ 0 };
    std::atomic<uint64_t> m_suppressedErrors{ 0 };

    std::mutex m_queueLock;
    std::condition_variable m_queueCv;
    std::deque<Sample> m_queue;
    bool m_bRunning = false;
    std::thread m_worker;
};

}   // namespace Node
}   // namespace QC

#endif   // QRB_QC_NODE_IMU_IMPL_HPP
