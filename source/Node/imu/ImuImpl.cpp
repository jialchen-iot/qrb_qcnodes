// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "ImuImpl.hpp"
#include "XsensTime.hpp"

#include <time.h>

#include <chrono>
#include <cstdint>
#include <exception>
#include <utility>

namespace QC
{
namespace Node
{

namespace
{

using libs::XsensIface::kNsPerSampleTimeTick;
using libs::XsensIface::XsensPacket_t;
using QRB::Memory::ImuDescriptor_t;

constexpr int64_t kNsPerSec = 1000000000;

/* The IMU node whose application callback runs on this thread, to reject Stop() from it: Stop()
 * waits for the delivery thread, which is the one running the callback. */
thread_local const void *tl_pCallbackOwner = nullptr;

int64_t ClockNs( clockid_t clock )
{
    struct timespec ts = {};
    (void) clock_gettime( clock, &ts );
    return static_cast<int64_t>( ts.tv_sec ) * kNsPerSec + static_cast<int64_t>( ts.tv_nsec );
}

/** @brief A covariance with the variance of the standard deviations on the diagonal. */
void SetDiagonal( double ( &covariance )[9], const double ( &stddev )[3] )
{
    for ( double &element : covariance )
    {
        element = 0.0;
    }
    covariance[0] = stddev[0] * stddev[0];
    covariance[4] = stddev[1] * stddev[1];
    covariance[8] = stddev[2] * stddev[2];
}

/** @brief The covariance of an estimate the sensor does not output: element 0 is -1. */
void SetUnknown( double ( &covariance )[9] )
{
    for ( double &element : covariance )
    {
        element = 0.0;
    }
    covariance[0] = -1.0;
}

}   // namespace

ImuImpl::ImuImpl( QCNodeID_t &nodeId, Logger &logger, ImuMonitoring &monitor )
    : m_nodeId( nodeId ),
      m_logger( logger ),
      m_monitor( monitor )
{}

ImuImpl::~ImuImpl()
{
    (void) StopStreaming();
    Reset();
}

QCStatus_e
ImuImpl::Initialize( const ImuConfig_t &config, QCNodeEventCallBack_t callback,
                     std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers )
{
    QCStatus_e status = QC_STATUS_OK;
    bool bTouched = false; /* the node took the configuration and may hold a sensor */

    if ( QC_OBJECT_STATE_INITIAL != m_state )
    {
        QC_ERROR( "IMU init failed due to wrong state: %d", m_state.load() );
        status = QC_STATUS_BAD_STATE;
    }
    else if ( nullptr == callback )
    {
        QC_ERROR( "IMU requires an event callback" );
        status = QC_STATUS_BAD_ARGUMENTS;
    }
    else if ( false == buffers.empty() )
    {
        QC_ERROR( "IMU takes no buffers, got %u", static_cast<uint32_t>( buffers.size() ) );
        status = QC_STATUS_BAD_ARGUMENTS;
    }
    else
    {
        bTouched = true;
        m_config = config;
        m_callback = callback;
        status = OpenSensor();
    }

    if ( QC_STATUS_OK == status )
    {
        m_monitor.Reset();
        m_state = QC_OBJECT_STATE_READY;
    }
    else if ( bTouched )
    {
        Reset();
    }
    else
    {
        /* nothing was changed */
    }

    return status;
}

QCStatus_e ImuImpl::OpenSensor()
{
    QCStatus_e status = QC_STATUS_OK;
    QRB::Memory::FrameId_t frameId;

    // The descriptors hold a fixed-size frame id, check it once here.
    if ( QC_STATUS_OK != frameId.Assign( m_config.frameId.c_str() ) )
    {
        QC_ERROR( "frame id '%s' is longer than %u characters", m_config.frameId.c_str(),
                  static_cast<uint32_t>( QRB::Memory::QRB_FRAME_ID_MAX_LEN ) );
        status = QC_STATUS_BAD_ARGUMENTS;
    }
    else
    {
        m_pDevice = libs::XsensIface::CreateXsensDevice();
        if ( nullptr == m_pDevice )
        {
            QC_ERROR( "failed to create the sensor interface" );
            status = QC_STATUS_FAIL;
        }
    }

    if ( QC_STATUS_OK == status )
    {
        libs::XsensIface::XsensOpenParams_t params;
        libs::XsensIface::XsensDeviceInfo_t info;
        std::string errors;

        params.port = m_config.port;
        params.baudrate = m_config.baudrate;
        params.deviceId = m_config.deviceId;
        params.configureOutput = m_config.configureDevice;
        params.outputDataRate = m_config.outputDataRate;

        status = m_pDevice->Open( params, info, errors );
        if ( QC_STATUS_OK != status )
        {
            QC_ERROR( "failed to open the sensor: %s", errors.c_str() );
        }
        else
        {
            QC_INFO( "opened %s (device %s, firmware %s) on %s at %u baud",
                     info.productCode.c_str(), info.deviceId.c_str(), info.firmware.c_str(),
                     info.port.c_str(), info.baudrate );
        }
    }

    return status;
}

void ImuImpl::Reset()
{
    if ( nullptr != m_pDevice )
    {
        m_pDevice->Close();
        m_pDevice.reset();
    }
    m_callback = nullptr;
}

void ImuImpl::StartRun()
{
    m_received = 0;
    m_bHaveCounter = false;
    m_bTimeBaseDecided = false;
    m_bUtcBase = false;
    m_bHaveAnchor = false;
    m_bHaveChain = false;
    m_lastErrorLogNs = 0;
    m_suppressedErrors = 0;

    std::lock_guard<std::mutex> lock( m_queueLock );
    m_queue.clear();
    m_bRunning = true;
}

QCStatus_e ImuImpl::Start()
{
    QCStatus_e status = QC_STATUS_OK;

    if ( QC_OBJECT_STATE_READY != m_state )
    {
        QC_ERROR( "IMU start failed due to wrong state: %d", m_state.load() );
        status = QC_STATUS_BAD_STATE;
    }
    else
    {
        std::string errors;

        StartRun();
        try
        {
            m_worker = std::thread( &ImuImpl::DeliveryMain, this );
        }
        catch ( const std::exception &e )
        {
            QC_ERROR( "failed to start the delivery thread: %s", e.what() );
            status = QC_STATUS_FAIL;
        }

        if ( QC_STATUS_OK != status )
        {
            std::lock_guard<std::mutex> lock( m_queueLock );
            m_bRunning = false;
        }
        else
        {
            // Running before the first sample can arrive, so that it is delivered as running.
            m_state = QC_OBJECT_STATE_RUNNING;
            m_bAccepting = true;
            status = m_pDevice->Start(
                    [this]( const XsensPacket_t &packet ) { OnPacket( packet ); },
                    [this]( const std::string &text ) { OnSensorError( text ); }, errors );
            if ( QC_STATUS_OK == status )
            {
                m_bDeviceStarted = true;
            }
            else
            {
                QC_ERROR( "failed to start the sensor: %s", errors.c_str() );
                (void) StopStreaming();
                m_state = QC_OBJECT_STATE_READY;
            }
        }
    }

    return status;
}

uint64_t ImuImpl::NumberOf( const XsensPacket_t &packet )
{
    // The 16-bit packet counter of the sensor, continued over its wrap. The signed difference of
    // two counters is the step: 1 for the next packet, more if packets were lost on the way, and
    // negative for one that comes late.
    if ( false == m_bHaveCounter )
    {
        m_bHaveCounter = true;
        m_counterCount = packet.packetCounter;
    }
    else
    {
        const int16_t step = static_cast<int16_t>(
                static_cast<uint16_t>( packet.packetCounter - m_prevCounter ) );

        m_counterCount = static_cast<uint64_t>( static_cast<int64_t>( m_counterCount ) + step );
        if ( step > 1 )
        {
            m_monitor.AddLost( static_cast<uint64_t>( step - 1 ) );
        }
    }
    m_prevCounter = packet.packetCounter;

    return m_counterCount;
}

void ImuImpl::OnPacket( const XsensPacket_t &packet )
{
    if ( m_bAccepting )
    {
        // A packet without any of the three estimates, e.g. only a status, is not a sample.
        const bool bSample =
                packet.hasOrientation || packet.hasAngularVelocity || packet.hasLinearAcceleration;
        // The sensor numbers every packet, whether it is a sample or not: a gap is a loss.
        const uint64_t counted = packet.hasPacketCounter ? NumberOf( packet ) : 0;

        if ( bSample )
        {
            Sample sample;
            sample.packet = packet;
            sample.timestampNs = StampNs( packet );
            sample.id = packet.hasPacketCounter ? counted : m_received++;

            {
                std::lock_guard<std::mutex> lock( m_queueLock );
                if ( m_queue.size() >= m_config.queueSize )
                {
                    // The callback is behind: drop the oldest sample, as the driver does.
                    m_queue.pop_front();
                    m_monitor.IncDrop();
                }
                m_queue.push_back( sample );
            }
            m_queueCv.notify_one();
        }
    }
}

void ImuImpl::OnSensorError( const std::string &text )
{
    m_monitor.IncError();

    // The sensor can report the same error with every packet, e.g. a data overflow: log one a
    // second, the monitoring counts them all. Logging from the thread of the sensor for each of
    // them would slow it down, and make the overflow worse.
    const int64_t now = ClockNs( CLOCK_MONOTONIC );
    int64_t last = m_lastErrorLogNs.load();

    if ( ( ( now - last ) >= kNsPerSec ) && m_lastErrorLogNs.compare_exchange_strong( last, now ) )
    {
        QC_ERROR( "IMU sensor error: %s (%llu more since the last message)", text.c_str(),
                  static_cast<unsigned long long>( m_suppressedErrors.exchange( 0 ) ) );
    }
    else
    {
        m_suppressedErrors++;
    }
}

uint64_t ImuImpl::StampNs( const XsensPacket_t &packet )
{
    // In the CLOCK_REALTIME domain: the UTC time of the sensor is, and the sample time is counted
    // from the host time of the first sample.
    int64_t ns = 0;

    if ( QC_IMU_TIME_SOURCE_HOST == m_config.timeSource )
    {
        ns = ClockNs( CLOCK_REALTIME );
    }
    else
    {
        if ( false == m_bTimeBaseDecided )
        {
            // Once for the run: a base that changes while the sensor runs, e.g. when a GNSS sensor
            // gets its fix, or when the UTC time comes with some of the packets only, would step
            // the stamps, and a step back is the worst thing for whoever integrates them.
            m_bUtcBase = ( QC_IMU_TIME_SOURCE_MTI_UTC == m_config.timeSource ) && packet.hasUtcTime;
            m_bTimeBaseDecided = true;
        }
        ns = m_bUtcBase ? UtcBaseNs( packet ) : SampleTimeBaseNs( packet );
    }

    if ( QC_IMU_CLOCK_MONOTONIC == m_config.clock )
    {
        ns += ClockNs( CLOCK_MONOTONIC ) - ClockNs( CLOCK_REALTIME );
    }

    return ( ns < 0 ) ? 0u : static_cast<uint64_t>( ns );
}

int64_t ImuImpl::UtcBaseNs( const XsensPacket_t &packet )
{
    int64_t ns = 0;

    if ( packet.hasUtcTime )
    {
        ns = static_cast<int64_t>( packet.utcTimeNs );
        if ( packet.hasSampleTime )
        {
            m_anchorUtcNs = ns;
            m_anchorSampleTime = packet.sampleTime;
            m_bHaveAnchor = true;
        }
    }
    else if ( m_bHaveAnchor && packet.hasSampleTime )
    {
        // The UTC time comes with some of the packets only: the others follow the sample time of
        // the sensor from the last one, which is as smooth as the UTC time itself.
        ns = m_anchorUtcNs +
             static_cast<int64_t>( packet.sampleTime - m_anchorSampleTime ) * kNsPerSampleTimeTick;
    }
    else
    {
        ns = ClockNs( CLOCK_REALTIME );
    }

    return ns;
}

int64_t ImuImpl::SampleTimeBaseNs( const XsensPacket_t &packet )
{
    int64_t ns = 0;

    if ( packet.hasSampleTime )
    {
        // The sample time has an arbitrary origin: the first sample gets the host time, the next
        // ones follow the counter of the sensor.
        if ( false == m_bHaveChain )
        {
            m_chainHostNs = ClockNs( CLOCK_REALTIME );
            m_chainFirstSampleTime = packet.sampleTime;
            m_bHaveChain = true;
        }
        ns = m_chainHostNs + static_cast<int64_t>( packet.sampleTime - m_chainFirstSampleTime ) *
                                     kNsPerSampleTimeTick;
    }
    else
    {
        ns = ClockNs( CLOCK_REALTIME );
    }

    return ns;
}

void ImuImpl::Fill( ImuDescriptor_t &imu, const Sample &sample ) const
{
    const XsensPacket_t &packet = sample.packet;

    imu.timestampNs = sample.timestampNs;
    imu.id = sample.id;

    // An estimate the sensor does not output is unknown, as sensor_msgs/Imu defines it.
    if ( packet.hasOrientation )
    {
        imu.orientation.x = packet.orientation[0];
        imu.orientation.y = packet.orientation[1];
        imu.orientation.z = packet.orientation[2];
        imu.orientation.w = packet.orientation[3];
        SetDiagonal( imu.orientation_covariance, m_config.orientationStddev );
    }
    else
    {
        imu.orientation = QRB::Memory::Quaternion_t();
        SetUnknown( imu.orientation_covariance );
    }

    if ( packet.hasAngularVelocity )
    {
        imu.angular_velocity.x = packet.angularVelocity[0];
        imu.angular_velocity.y = packet.angularVelocity[1];
        imu.angular_velocity.z = packet.angularVelocity[2];
        SetDiagonal( imu.angular_velocity_covariance, m_config.angularVelocityStddev );
    }
    else
    {
        imu.angular_velocity = QRB::Memory::Vector3d_t();
        SetUnknown( imu.angular_velocity_covariance );
    }

    if ( packet.hasLinearAcceleration )
    {
        imu.linear_acceleration.x = packet.linearAcceleration[0];
        imu.linear_acceleration.y = packet.linearAcceleration[1];
        imu.linear_acceleration.z = packet.linearAcceleration[2];
        SetDiagonal( imu.linear_acceleration_covariance, m_config.linearAccelerationStddev );
    }
    else
    {
        imu.linear_acceleration = QRB::Memory::Vector3d_t();
        SetUnknown( imu.linear_acceleration_covariance );
    }
}

void ImuImpl::Deliver( ImuDescriptor_t &imu )
{
    NodeFrameDescriptorFlat<1> frameDesc;
    (void) frameDesc.SetBuffer( 0, imu );
    QCNodeEventInfo_t eventInfo( frameDesc, m_nodeId, QC_STATUS_OK, m_state.load() );

    tl_pCallbackOwner = this;
    m_callback( eventInfo );
    tl_pCallbackOwner = nullptr;
}

void ImuImpl::DeliveryMain()
{
    ImuDescriptor_t imu;
    const std::chrono::milliseconds timeout( m_config.timeoutMs );
    std::unique_lock<std::mutex> lock( m_queueLock );

    (void) imu.frameId.Assign( m_config.frameId.c_str() ); /* length checked in OpenSensor() */

    while ( m_bRunning )
    {
        const bool bWoken = m_queueCv.wait_for( lock, timeout, [this]() {
            return ( false == m_queue.empty() ) || ( false == m_bRunning );
        } );

        if ( false == bWoken )
        {
            // A period of timeoutMs went by without any sample.
            m_monitor.IncTimeout();
            QC_WARN( "no IMU sample within %u ms", m_config.timeoutMs );
        }
        else if ( m_bRunning && ( false == m_queue.empty() ) )
        {
            const Sample sample = m_queue.front();
            m_queue.pop_front();

            lock.unlock();
            Fill( imu, sample );
            m_monitor.OnSample( imu.timestampNs );
            Deliver( imu );
            lock.lock();
        }
        else
        {
            /* stopped */
        }
    }
}

QCStatus_e ImuImpl::ReleaseFrame( QCFrameDescriptorNodeIfs &frameDesc )
{
    QCStatus_e status = QC_STATUS_OK;
    const QCObjectState_e state = m_state;
    const QCBufferDescriptorBase_t &bufDesc = frameDesc.GetBuffer( 0 );

    if ( ( QC_OBJECT_STATE_RUNNING != state ) && ( QC_OBJECT_STATE_READY != state ) )
    {
        QC_ERROR( "IMU release failed due to wrong state: %d", state );
        status = QC_STATUS_BAD_STATE;
    }
    else if ( nullptr == dynamic_cast<const ImuDescriptor_t *>( &bufDesc ) )
    {
        QC_ERROR( "the buffer to release is not an ImuDescriptor_t" );
        status = QC_STATUS_INVALID_BUF;
    }
    else
    {
        /* An IMU sample holds no buffer: nothing to give back. */
    }

    return status;
}

QCStatus_e ImuImpl::StopStreaming()
{
    QCStatus_e status = QC_STATUS_OK;

    m_bAccepting = false;

    if ( m_bDeviceStarted )
    {
        // Waits for the OnPacket() in flight, which takes m_queueLock: it is not held here. No
        // callback of the sensor runs after it, whatever it returns.
        status = m_pDevice->Stop();
        m_bDeviceStarted = false;
    }

    {
        std::lock_guard<std::mutex> lock( m_queueLock );
        m_bRunning = false;
    }
    m_queueCv.notify_all();
    if ( m_worker.joinable() )
    {
        m_worker.join();
    }

    {
        // The samples not delivered yet are dropped.
        std::lock_guard<std::mutex> lock( m_queueLock );
        m_queue.clear();
    }

    return status;
}

QCStatus_e ImuImpl::Stop()
{
    QCStatus_e status = QC_STATUS_OK;

    if ( QC_OBJECT_STATE_RUNNING != m_state )
    {
        QC_ERROR( "IMU stop failed due to wrong state: %d", m_state.load() );
        status = QC_STATUS_BAD_STATE;
    }
    else if ( this == tl_pCallbackOwner )
    {
        QC_ERROR( "IMU Stop must not be called from the event callback" );
        status = QC_STATUS_BAD_STATE;
    }
    else
    {
        status = StopStreaming();
        if ( QC_STATUS_OK != status )
        {
            // The node is stopped, whatever the sensor did: it can start again, which puts the
            // sensor in its configuration mode first.
            QC_ERROR( "the sensor did not confirm that it stopped measuring: %d", status );
        }
        m_state = QC_OBJECT_STATE_READY;
    }

    return status;
}

QCStatus_e ImuImpl::DeInitialize()
{
    QCStatus_e status = QC_STATUS_OK;

    if ( QC_OBJECT_STATE_READY != m_state )
    {
        QC_ERROR( "IMU deinit failed due to wrong state: %d", m_state.load() );
        status = QC_STATUS_BAD_STATE;
    }
    else
    {
        Reset();
        m_state = QC_OBJECT_STATE_INITIAL;
    }

    return status;
}

}   // namespace Node
}   // namespace QC
