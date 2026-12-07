// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "LidarImpl.hpp"

#include "QC/Node/NodeFrameDescriptor.hpp"

#include <algorithm>
#include <cstring>
#include <exception>
#include <iterator>
#include <system_error>
#include <time.h>

namespace QC
{
namespace Node
{

using QRB::Memory::ImuDescriptor_t;
using QRB::Memory::PointCloudDescriptor_t;
using QRB::Memory::PointField_t;
using QRB::Memory::Vendor::Livox::CustomMsgDescriptor_t;
using QRB::Memory::Vendor::Livox::CustomPoint_t;

namespace
{

/** @brief Standard gravity, m/s^2 per g. */
constexpr double kStandardGravity = 9.80665;

uint64_t HostNowNs()
{
    struct timespec ts;
    (void) clock_gettime( CLOCK_REALTIME, &ts );
    return static_cast<uint64_t>( ts.tv_sec ) * 1000000000ULL + static_cast<uint64_t>( ts.tv_nsec );
}

}   // namespace

uint32_t QCLidarPointStep( QCLidarPointFormat_e format )
{
    uint32_t step = 0U;
    switch ( format )
    {
        case QC_LIDAR_POINT_LIVOX:
            step = 26U;
            break;
        case QC_LIDAR_POINT_LIVOX_CUSTOM:
            step = static_cast<uint32_t>( sizeof( CustomPoint_t ) );   // 20
            break;
        default:
            break;
    }
    return step;
}

LidarImpl::LidarImpl( QCNodeID_t &nodeId, Logger &logger, Lidar::DriverFactory_t factory )
    : m_nodeId( nodeId ),
      m_logger( logger ),
      m_factory( std::move( factory ) ),
      m_state( QC_OBJECT_STATE_INITIAL ),
      m_frameMode( QC_LIDAR_FRAME_MODE_TIME ),
      m_pointFormat( QC_LIDAR_POINT_LIVOX_CUSTOM ),
      m_timestampSource( QC_LIDAR_TIMESTAMP_AUTO ),
      m_pointStep( 16U ),
      m_frameIntervalNs( 0U ),
      m_bFilterZeroPoints( false ),
      m_pointsSlot( QC_NODE_LIDAR_POINTS_BUFFER_ID ),
      m_imuSlot( QC_NODE_LIDAR_IMU_BUFFER_ID ),
      m_imuAccelScale( 1.0 ),
      m_bFrameOpen( false ),
      m_curSlot( NO_SLOT ),
      m_frameStartNs( 0U ),
      m_packetsReceived( 0U ),
      m_framesPublished( 0U ),
      m_framesDropped( 0U ),
      m_pointsDropped( 0U ),
      m_deviceState( QC_LIDAR_DEVICE_UNKNOWN ),
      m_deviceConfigErrors( 0U ),
      m_imuSamplesReceived( 0U ),
      m_imuSamplesPublished( 0U ),
      m_imuSamplesDropped( 0U ),
      m_queueHead( 0U ),
      m_queueCount( 0U ),
      m_eventsQueued( 0U ),
      m_bStopDelivery( true ),
      m_deliveryThreadId( std::thread::id() )
{}

LidarImpl::~LidarImpl()
{
    if ( QC_OBJECT_STATE_RUNNING == m_state )
    {
        (void) Stop();
    }
    if ( QC_OBJECT_STATE_READY == m_state )
    {
        (void) DeInitialize();
    }
}

void LidarImpl::SetLayout( OutputSlot_t &slot ) const
{
    if ( nullptr != slot.pCustom )
    {
        // livox_ros_driver2::msg::CustomMsg; one lidar, so lidar_id 0, rsvd 0.
        CustomMsgDescriptor_t &msg = *slot.pCustom;
        (void) msg.frameId.Assign( m_frameId.c_str() );
        msg.lidarId = 0U;
        std::fill( std::begin( msg.rsvd ), std::end( msg.rsvd ), static_cast<uint8_t>( 0U ) );
        ResetFrame( slot );
        return;
    }

    // livox_ros_driver2 PointCloud2 (LivoxPointXyzrtlt)
    PointCloudDescriptor_t &cloud = *slot.pCloud;
    uint32_t n = 0U;
    cloud.fields[n++] = PointField_t( "x", 0U, QRB::Memory::POINT_FIELD_TYPE_FLOAT32 );
    cloud.fields[n++] = PointField_t( "y", 4U, QRB::Memory::POINT_FIELD_TYPE_FLOAT32 );
    cloud.fields[n++] = PointField_t( "z", 8U, QRB::Memory::POINT_FIELD_TYPE_FLOAT32 );
    cloud.fields[n++] = PointField_t( "intensity", 12U, QRB::Memory::POINT_FIELD_TYPE_FLOAT32 );
    cloud.fields[n++] = PointField_t( "tag", 16U, QRB::Memory::POINT_FIELD_TYPE_UINT8 );
    cloud.fields[n++] = PointField_t( "line", 17U, QRB::Memory::POINT_FIELD_TYPE_UINT8 );
    cloud.fields[n++] = PointField_t( "timestamp", 18U, QRB::Memory::POINT_FIELD_TYPE_FLOAT64 );
    cloud.numFields = n;
    cloud.isBigEndian = false;
    cloud.pointStep = m_pointStep;
    cloud.height = 1U;
    cloud.isDense = true;   // no NaN/Inf is ever written
    (void) cloud.frameId.Assign( m_frameId.c_str() );
    ResetFrame( slot );
}

void LidarImpl::ResetFrame( OutputSlot_t &slot ) const
{
    slot.numPoints = 0U;
    if ( nullptr != slot.pCustom )
    {
        slot.pCustom->pointNum = 0U;
    }
    else
    {
        slot.pCloud->width = 0U;
        slot.pCloud->rowStep = 0U;
    }
    slot.pDesc->validSize = 0U;
}

QCStatus_e LidarImpl::RegisterBuffers(
        const LidarConfig_t &config,
        std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers )
{
    QCStatus_e status = QC_STATUS_OK;

    m_slots.clear();
    m_freeSlots.clear();
    m_slots.reserve( config.bufferIds.size() );

    for ( uint32_t bufferId : config.bufferIds )
    {
        if ( bufferId >= buffers.size() )
        {
            QC_ERROR( "outputBuffers lidar: buffer %u out of range, %zu buffers given", bufferId,
                      buffers.size() );
            status = QC_STATUS_OUT_OF_BOUND;
            break;
        }

        // The descriptor type follows pointFormat.
        OutputSlot_t slot = {};
        bool bCustom = ( QC_LIDAR_POINT_LIVOX_CUSTOM == m_pointFormat );
        if ( bCustom )
        {
            slot.pCustom = dynamic_cast<CustomMsgDescriptor_t *>( &buffers[bufferId].get() );
            slot.pDesc = slot.pCustom;
        }
        else
        {
            slot.pCloud = dynamic_cast<PointCloudDescriptor_t *>( &buffers[bufferId].get() );
            slot.pDesc = slot.pCloud;
        }
        if ( nullptr == slot.pDesc )
        {
            QC_ERROR( "buffer %u is not a %s, as pointFormat needs", bufferId,
                      bCustom ? "Vendor::Livox::CustomMsgDescriptor" : "PointCloudDescriptor" );
            status = QC_STATUS_INVALID_BUF;
            break;
        }
        QC::Memory::BufferDescriptor_t *pDesc = slot.pDesc;
        if ( ( nullptr == pDesc->pBuf ) || ( pDesc->offset > pDesc->size ) ||
             ( ( pDesc->size - pDesc->offset ) < m_pointStep ) )
        {
            QC_ERROR( "buffer %u has no room for one %u byte point", bufferId, m_pointStep );
            status = QC_STATUS_INVALID_BUF;
            break;
        }
        for ( const OutputSlot_t &other : m_slots )
        {
            if ( other.pDesc->pBuf == pDesc->pBuf )
            {
                QC_ERROR( "buffer %u is listed twice", bufferId );
                status = QC_STATUS_BAD_ARGUMENTS;
                break;
            }
        }
        if ( QC_STATUS_OK != status )
        {
            break;
        }

        slot.maxPoints = static_cast<uint32_t>( ( pDesc->size - pDesc->offset ) / m_pointStep );
        slot.numPoints = 0U;
        slot.bFree = true;
        m_slots.push_back( slot );
    }

    if ( QC_STATUS_OK == status )
    {
        for ( size_t i = 0; i < m_slots.size(); i++ )
        {
            SetLayout( m_slots[i] );
            m_freeSlots.push_back( static_cast<int32_t>( i ) );
        }
    }
    else
    {
        m_slots.clear();
    }

    return status;
}

QCStatus_e LidarImpl::RegisterImuBuffers(
        const LidarConfig_t &config,
        std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers )
{
    QCStatus_e status = QC_STATUS_OK;

    m_imuSlots.clear();
    m_freeImuSlots.clear();
    m_imuSlots.reserve( config.imuBufferIds.size() );

    for ( uint32_t bufferId : config.imuBufferIds )
    {
        if ( bufferId >= buffers.size() )
        {
            QC_ERROR( "outputBuffers imu: buffer %u out of range, %zu buffers given", bufferId,
                      buffers.size() );
            status = QC_STATUS_OUT_OF_BOUND;
            break;
        }

        // The sample lives in the descriptor itself, pBuf is not used.
        ImuDescriptor_t *pImu = dynamic_cast<ImuDescriptor_t *>( &buffers[bufferId].get() );
        if ( nullptr == pImu )
        {
            QC_ERROR( "buffer %u is not an ImuDescriptor", bufferId );
            status = QC_STATUS_INVALID_BUF;
            break;
        }
        for ( const ImuSlot_t &slot : m_imuSlots )
        {
            if ( slot.pImu == pImu )
            {
                QC_ERROR( "IMU buffer %u is listed twice", bufferId );
                status = QC_STATUS_BAD_ARGUMENTS;
                break;
            }
        }
        if ( QC_STATUS_OK != status )
        {
            break;
        }

        ImuSlot_t slot;
        slot.pImu = pImu;
        slot.bFree = true;
        m_imuSlots.push_back( slot );
    }

    if ( QC_STATUS_OK == status )
    {
        for ( size_t i = 0; i < m_imuSlots.size(); i++ )
        {
            (void) m_imuSlots[i].pImu->frameId.Assign( m_imuFrameId.c_str() );
            m_freeImuSlots.push_back( static_cast<int32_t>( i ) );
        }
    }
    else
    {
        m_imuSlots.clear();
    }

    return status;
}

bool LidarImpl::InCallback() const
{
    return std::this_thread::get_id() == m_deliveryThreadId.load();
}

uint64_t LidarImpl::StampNs( uint64_t sensorTimestampNs, bool bTimeSynced ) const
{
    bool bSensorClock = ( QC_LIDAR_TIMESTAMP_SENSOR == m_timestampSource ) ||
                        ( ( QC_LIDAR_TIMESTAMP_AUTO == m_timestampSource ) && bTimeSynced );
    return bSensorClock ? sensorTimestampNs : HostNowNs();
}

void LidarImpl::ReleaseDriver()
{
    if ( nullptr != m_pDriver )
    {
        // Joins the driver threads: no OnPacket()/OnDriverEvent() runs after this.
        m_pDriver->Uninit();
        m_pDriver->SetPacketCallback( nullptr );
        m_pDriver->SetEventCallback( nullptr );
        m_pDriver->SetImuCallback( nullptr );
        m_pDriver.reset();
    }
}

QCStatus_e LidarImpl::Initialize(
        const LidarConfig_t &config, QCNodeEventCallBack_t callback,
        std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers )
{
    QCStatus_e status = QC_STATUS_OK;
    std::string errors;

    if ( QC_OBJECT_STATE_INITIAL != m_state )
    {
        QC_ERROR( "Lidar not in initial state: %d", m_state.load() );
        return QC_STATUS_BAD_STATE;
    }
    if ( nullptr == callback )
    {
        QC_ERROR( "event callback is required" );
        return QC_STATUS_BAD_ARGUMENTS;
    }

    m_state = QC_OBJECT_STATE_INITIALIZING;

    m_callback = callback;
    m_frameMode = config.frameMode;
    m_pointFormat = config.pointFormat;
    m_timestampSource = config.timestampSource;
    m_pointStep = QCLidarPointStep( config.pointFormat );
    m_frameIntervalNs = static_cast<uint64_t>( config.frameIntervalMs ) * 1000000U;
    m_bFilterZeroPoints = config.bFilterZeroPoints;
    m_frameId = config.frameId;
    m_imuFrameId = config.imuFrameId;
    m_pointsSlot = config.pointsGlobalBufferId;
    m_imuSlot = config.imuGlobalBufferId;
    m_imuAccelScale = config.bImuAccelInG ? 1.0 : kStandardGravity;
    m_bFrameOpen = false;
    m_curSlot = NO_SLOT;
    m_packetsReceived = 0U;
    m_framesPublished = 0U;
    m_framesDropped = 0U;
    m_pointsDropped = 0U;
    m_deviceState = QC_LIDAR_DEVICE_UNKNOWN;
    m_deviceConfigErrors = 0U;
    m_imuSamplesReceived = 0U;
    m_imuSamplesPublished = 0U;
    m_imuSamplesDropped = 0U;

    if ( m_factory )
    {
        m_pDriver = m_factory( config.driver );
    }
    if ( nullptr == m_pDriver )
    {
        QC_ERROR( "lidar driver \"%s\" is unknown or was not built", config.driver.c_str() );
        status = QC_STATUS_UNSUPPORTED;
    }

    if ( ( QC_STATUS_OK == status ) && ( QC_LIDAR_FRAME_MODE_DRIVER == m_frameMode ) &&
         !m_pDriver->HasFrameBoundary() )
    {
        QC_ERROR( "lidar driver \"%s\" has no frame boundary, use frameMode \"time\"",
                  config.driver.c_str() );
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    if ( QC_STATUS_OK == status )
    {
        status = RegisterBuffers( config, buffers );
    }

    if ( QC_STATUS_OK == status )
    {
        status = RegisterImuBuffers( config, buffers );
    }

    if ( QC_STATUS_OK == status )
    {
        // One event per slot at most: a push never fails.
        m_queue.assign( m_slots.size() + m_imuSlots.size(), Event_t{ NO_SLOT, false } );
        m_queueHead = 0U;
        m_queueCount = 0U;
        m_eventsQueued = 0U;

        m_pDriver->SetPacketCallback(
                [this]( const Library::LidarPacket_t &packet ) { OnPacket( packet ); } );
        m_pDriver->SetEventCallback(
                [this]( Library::LidarDriverEvent_e event, const char *detail ) {
                    OnDriverEvent( event, detail );
                } );
        m_pDriver->SetImuCallback(
                [this]( const Library::LidarImuSample_t &sample ) { OnImu( sample ); } );
        status = m_pDriver->Init( config.driverConfig, errors );
        if ( QC_STATUS_OK != status )
        {
            QC_ERROR( "lidar driver \"%s\" init failed: %s", config.driver.c_str(),
                      errors.c_str() );
        }
    }

    if ( QC_STATUS_OK == status )
    {
        m_state = QC_OBJECT_STATE_READY;
        QC_INFO( "Lidar initialized: driver %s, %zu output buffers, %zu IMU buffers, %u ms frames",
                 config.driver.c_str(), m_slots.size(), m_imuSlots.size(), config.frameIntervalMs );
    }
    else
    {
        ReleaseDriver();
        m_slots.clear();
        m_freeSlots.clear();
        m_imuSlots.clear();
        m_freeImuSlots.clear();
        m_queue.clear();
        m_callback = nullptr;
        m_state = QC_OBJECT_STATE_INITIAL;
    }

    return status;
}

QCStatus_e LidarImpl::Start()
{
    QCStatus_e status = QC_STATUS_OK;

    if ( QC_OBJECT_STATE_READY != m_state )
    {
        QC_ERROR( "Lidar not in ready state: %d", m_state.load() );
        return QC_STATUS_BAD_STATE;
    }

    m_state = QC_OBJECT_STATE_STARTING;
    {
        std::lock_guard<std::mutex> lock( m_lock );
        m_bFrameOpen = false;
        m_curSlot = NO_SLOT;
        m_bStopDelivery = false;
    }

    try
    {
        m_deliveryThread = std::thread( &LidarImpl::DeliveryLoop, this );
        m_deliveryThreadId = m_deliveryThread.get_id();
    }
    catch ( const std::system_error &e )
    {
        QC_ERROR( "Lidar delivery thread not created: %s", e.what() );
        status = QC_STATUS_FAIL;
    }

    if ( QC_STATUS_OK == status )
    {
        status = m_pDriver->Start();
        if ( QC_STATUS_OK != status )
        {
            QC_ERROR( "lidar driver start failed: %d", status );
            StopDelivery();
        }
    }

    m_state = ( QC_STATUS_OK == status ) ? QC_OBJECT_STATE_RUNNING : QC_OBJECT_STATE_READY;

    return status;
}

QCStatus_e LidarImpl::Stop()
{
    if ( QC_OBJECT_STATE_RUNNING != m_state )
    {
        QC_ERROR( "Lidar not in running state: %d", m_state.load() );
        return QC_STATUS_BAD_STATE;
    }

    // Packets are gated on m_state, the driver may keep streaming.
    m_state = QC_OBJECT_STATE_STOPING;
    QCStatus_e status = m_pDriver->Stop();
    if ( QC_STATUS_OK != status )
    {
        QC_WARN( "lidar driver stop failed: %d", status );
    }
    // Waits for the callback in progress: no callback runs once Stop() returns.
    StopDelivery();
    {
        std::lock_guard<std::mutex> lock( m_lock );
        DiscardOpenFrameLocked();
    }
    m_state = QC_OBJECT_STATE_READY;

    return QC_STATUS_OK;
}

QCStatus_e LidarImpl::DeInitialize()
{
    if ( QC_OBJECT_STATE_READY != m_state )
    {
        QC_ERROR( "Lidar not in ready state: %d", m_state.load() );
        return QC_STATUS_BAD_STATE;
    }

    m_state = QC_OBJECT_STATE_DEINITIALIZING;
    ReleaseDriver();
    {
        std::lock_guard<std::mutex> lock( m_lock );
        m_slots.clear();
        m_freeSlots.clear();
        m_imuSlots.clear();
        m_freeImuSlots.clear();
        m_queue.clear();
        m_queueHead = 0U;
        m_queueCount = 0U;
        m_bFrameOpen = false;
        m_curSlot = NO_SLOT;
    }
    m_callback = nullptr;
    m_state = QC_OBJECT_STATE_INITIAL;

    return QC_STATUS_OK;
}

QCStatus_e LidarImpl::ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frameDesc )
{
    QCStatus_e status = QC_STATUS_INVALID_BUF;
    QCObjectState_e state = m_state;

    // Buffers may still come back while stopping and after Stop(): the slots stay until
    // DeInitialize().
    if ( ( QC_OBJECT_STATE_RUNNING != state ) && ( QC_OBJECT_STATE_STOPING != state ) &&
         ( QC_OBJECT_STATE_READY != state ) )
    {
        QC_ERROR( "Lidar not in running, stopping or ready state: %d", state );
        return QC_STATUS_BAD_STATE;
    }

    // A frame descriptor carries a point cloud or an IMU sample, as published.
    QCBufferDescriptorBase_t &cloudDesc = frameDesc.GetBuffer( m_pointsSlot );
    QCBufferDescriptorBase_t &imuDesc = frameDesc.GetBuffer( m_imuSlot );

    std::lock_guard<std::mutex> lock( m_lock );
    status = ReturnCloudLocked( cloudDesc );
    if ( QC_STATUS_INVALID_BUF == status )
    {
        status = ReturnImuLocked( imuDesc );
    }

    if ( QC_STATUS_INVALID_BUF == status )
    {
        QC_ERROR( "buffer %p was not registered at Initialize()", cloudDesc.pBuf );
    }

    return status;
}

QCStatus_e LidarImpl::ReturnCloudLocked( QCBufferDescriptorBase_t &bufDesc )
{
    QCStatus_e status = QC_STATUS_INVALID_BUF;

    for ( size_t i = 0; i < m_slots.size(); i++ )
    {
        if ( ( nullptr != bufDesc.pBuf ) && ( m_slots[i].pDesc->pBuf == bufDesc.pBuf ) )
        {
            if ( m_slots[i].bFree || ( m_curSlot == static_cast<int32_t>( i ) ) )
            {
                QC_ERROR( "buffer %zu is not held by the consumer", i );
                status = QC_STATUS_ALREADY;
            }
            else
            {
                ReleaseSlotLocked( static_cast<int32_t>( i ) );
                status = QC_STATUS_OK;
            }
            break;
        }
    }

    return status;
}

QCStatus_e LidarImpl::ReturnImuLocked( QCBufferDescriptorBase_t &bufDesc )
{
    QCStatus_e status = QC_STATUS_INVALID_BUF;

    // IMU descriptors carry no data buffer, they are matched by address.
    for ( size_t i = 0; i < m_imuSlots.size(); i++ )
    {
        ImuSlot_t &slot = m_imuSlots[i];
        if ( static_cast<QCBufferDescriptorBase_t *>( slot.pImu ) == &bufDesc )
        {
            if ( slot.bFree )
            {
                QC_ERROR( "IMU buffer %zu is not held by the consumer", i );
                status = QC_STATUS_ALREADY;
            }
            else
            {
                slot.bFree = true;
                m_freeImuSlots.push_back( static_cast<int32_t>( i ) );
                status = QC_STATUS_OK;
            }
            break;
        }
    }

    return status;
}

void LidarImpl::GetMonitorData( LidarMonitor_t &data )
{
    std::lock_guard<std::mutex> lock( m_lock );
    data.packetsReceived = m_packetsReceived;
    data.framesPublished = m_framesPublished;
    data.framesDropped = m_framesDropped;
    data.pointsDropped = m_pointsDropped;
    data.deviceState = m_deviceState.load();
    data.deviceConfigErrors = m_deviceConfigErrors.load();
    data.imuSamplesReceived = m_imuSamplesReceived.load();
    data.imuSamplesPublished = m_imuSamplesPublished;
    data.imuSamplesDropped = m_imuSamplesDropped;
    data.eventsQueued = m_eventsQueued;
}

void LidarImpl::OnImu( const Library::LidarImuSample_t &sample )
{
    int32_t slotIdx = NO_SLOT;

    if ( QC_OBJECT_STATE_RUNNING != m_state )
    {
        return;
    }
    m_imuSamplesReceived++;
    if ( m_imuSlots.empty() )
    {
        return;   // no imu outputBuffers: counted only
    }

    {
        std::lock_guard<std::mutex> lock( m_lock );
        if ( QC_OBJECT_STATE_RUNNING != m_state )
        {
            return;   // stopped meanwhile
        }
        if ( m_freeImuSlots.empty() )
        {
            m_imuSamplesDropped++;
            return;
        }
        slotIdx = m_freeImuSlots.front();
        m_freeImuSlots.pop_front();

        ImuSlot_t &slot = m_imuSlots[slotIdx];
        ImuDescriptor_t &imu = *slot.pImu;
        slot.bFree = false;

        imu.timestampNs = StampNs( sample.timestampNs, sample.bTimeSynced );
        (void) imu.frameId.Assign( m_imuFrameId.c_str() );
        // No orientation estimate: identity and all-zero covariance, as livox_ros_driver2.
        imu.orientation = QRB::Memory::Quaternion_t();
        std::fill( std::begin( imu.orientation_covariance ),
                   std::end( imu.orientation_covariance ), 0.0 );
        imu.angular_velocity.x = static_cast<double>( sample.gyroX );   // rad/s
        imu.angular_velocity.y = static_cast<double>( sample.gyroY );
        imu.angular_velocity.z = static_cast<double>( sample.gyroZ );
        // The driver reports g; kept in g (imuAccelInG, default), else m/s^2.
        imu.linear_acceleration.x = static_cast<double>( sample.accX ) * m_imuAccelScale;
        imu.linear_acceleration.y = static_cast<double>( sample.accY ) * m_imuAccelScale;
        imu.linear_acceleration.z = static_cast<double>( sample.accZ ) * m_imuAccelScale;
        // Covariances all zero, as livox_ros_driver2.
        std::fill( std::begin( imu.angular_velocity_covariance ),
                   std::end( imu.angular_velocity_covariance ), 0.0 );
        std::fill( std::begin( imu.linear_acceleration_covariance ),
                   std::end( imu.linear_acceleration_covariance ), 0.0 );

        EnqueueLocked( slotIdx, true );
    }
    m_cv.notify_one();
}

void LidarImpl::OnDriverEvent( Library::LidarDriverEvent_e event, const char *detail )
{
    const char *pDetail = ( nullptr == detail ) ? "" : detail;

    switch ( event )
    {
        case Library::LIDAR_DRIVER_EVENT_DEVICE_CONNECTED:
            m_deviceState = QC_LIDAR_DEVICE_CONNECTED;
            QC_INFO( "lidar device connected: %s", pDetail );
            break;
        case Library::LIDAR_DRIVER_EVENT_DEVICE_STREAMING:
            m_deviceState = QC_LIDAR_DEVICE_STREAMING;
            QC_INFO( "lidar device streaming: %s", pDetail );
            break;
        case Library::LIDAR_DRIVER_EVENT_DEVICE_CONFIG_FAILED:
            m_deviceState = QC_LIDAR_DEVICE_CONFIG_FAILED;
            m_deviceConfigErrors++;
            QC_ERROR( "lidar device configuration failed: %s", pDetail );
            break;
        default:
            break;
    }
}

void LidarImpl::OnPacket( const Library::LidarPacket_t &packet )
{
    bool bQueued = false;

    if ( QC_OBJECT_STATE_RUNNING != m_state )
    {
        return;
    }

    {
        std::lock_guard<std::mutex> lock( m_lock );
        if ( QC_OBJECT_STATE_RUNNING != m_state )
        {
            return;   // stopped meanwhile
        }
        m_packetsReceived++;

        // Close the open frame when this packet falls outside its window. A
        // timestamp going backwards (time sync just locked or was lost) closes
        // it too, rather than stretching the frame indefinitely. In driver
        // frame mode the window is only an upper bound.
        if ( m_bFrameOpen && ( ( packet.timestampNs < m_frameStartNs ) ||
                               ( ( packet.timestampNs - m_frameStartNs ) >= m_frameIntervalNs ) ) )
        {
            bQueued = CloseFrameLocked();
        }
        if ( !m_bFrameOpen )
        {
            OpenFrame( packet.timestampNs, packet.bTimeSynced );
        }
        AppendPoints( packet );
        if ( ( QC_LIDAR_FRAME_MODE_DRIVER == m_frameMode ) && packet.bFrameEnd )
        {
            bQueued = CloseFrameLocked() || bQueued;
        }
    }

    if ( bQueued )
    {
        m_cv.notify_one();
    }
}

void LidarImpl::OpenFrame( uint64_t sensorTimestampNs, bool bTimeSynced )
{
    m_bFrameOpen = true;
    m_frameStartNs = sensorTimestampNs;

    if ( m_freeSlots.empty() )
    {
        // Consumer is holding every buffer: drop this whole frame.
        m_curSlot = NO_SLOT;
        m_framesDropped++;
        return;
    }

    m_curSlot = m_freeSlots.front();
    m_freeSlots.pop_front();

    OutputSlot_t &slot = m_slots[m_curSlot];
    slot.bFree = false;
    slot.numPoints = 0U;
    uint64_t stampNs = StampNs( sensorTimestampNs, bTimeSynced );
    if ( nullptr != slot.pCustom )
    {
        // livox_ros_driver2: header.stamp = timebase = time of the first point.
        slot.pCustom->timestampNs = stampNs;
        slot.pCustom->timebase = stampNs;
    }
    else
    {
        slot.pCloud->timestampNs = stampNs;
    }
}

void LidarImpl::AppendPoints( const Library::LidarPacket_t &packet )
{
    if ( NO_SLOT == m_curSlot )
    {
        return;
    }

    OutputSlot_t &slot = m_slots[m_curSlot];
    uint8_t *pOut = static_cast<uint8_t *>( slot.pDesc->GetDataPtr() );

    for ( uint32_t i = 0; i < packet.numPoints; i++ )
    {
        const Library::LidarPoint_t &pt = packet.pPoints[i];

        if ( m_bFilterZeroPoints && ( 0.0f == pt.x ) && ( 0.0f == pt.y ) && ( 0.0f == pt.z ) )
        {
            continue;
        }
        if ( slot.numPoints >= slot.maxPoints )
        {
            m_pointsDropped++;
            continue;
        }

        uint8_t *pRow = pOut + static_cast<size_t>( slot.numPoints ) * m_pointStep;

        if ( nullptr != slot.pCustom )
        {
            // CustomPoint: offset_time in ns after the first point (CustomMsg::timebase).
            // A frame is at most 1 s long, so it fits in uint32. memcpy: pBuf + offset may
            // not be aligned for CustomPoint_t.
            CustomPoint_t cp;
            cp.offsetTime = static_cast<uint32_t>( ( packet.timestampNs - m_frameStartNs ) +
                                                   pt.offsetNs );
            cp.x = pt.x;
            cp.y = pt.y;
            cp.z = pt.z;
            cp.reflectivity =
                    static_cast<uint8_t>( std::min( std::max( pt.intensity, 0.0f ), 255.0f ) );
            cp.tag = pt.tag;
            cp.line = static_cast<uint8_t>( pt.ring );
            cp.pad = 0U;
            std::memcpy( pRow, &cp, sizeof( cp ) );
            slot.numPoints++;
            continue;
        }

        // livox: x, y, z, intensity, tag, line and the absolute point time in ns on the
        // frame clock, as livox_ros_driver2 "timestamp".
        // packet.timestampNs >= m_frameStartNs, OnPacket() closes the frame otherwise.
        uint64_t tNs = ( packet.timestampNs - m_frameStartNs ) + pt.offsetNs;
        float xyzi[4] = { pt.x, pt.y, pt.z, pt.intensity };
        uint8_t tagLine[2] = { pt.tag, static_cast<uint8_t>( pt.ring ) };
        double ts = static_cast<double>( slot.pCloud->timestampNs + tNs );
        std::memcpy( pRow, xyzi, sizeof( xyzi ) );
        std::memcpy( pRow + 16, tagLine, sizeof( tagLine ) );
        std::memcpy( pRow + 18, &ts, sizeof( ts ) );
        slot.numPoints++;
    }
}

bool LidarImpl::CloseFrameLocked()
{
    bool bQueued = false;

    if ( NO_SLOT != m_curSlot )
    {
        OutputSlot_t &slot = m_slots[m_curSlot];

        if ( nullptr != slot.pCustom )
        {
            slot.pCustom->pointNum = slot.numPoints;
        }
        else
        {
            slot.pCloud->height = 1U;
            slot.pCloud->width = slot.numPoints;
            slot.pCloud->rowStep = slot.numPoints * m_pointStep;
        }
        slot.pDesc->validSize = static_cast<size_t>( slot.numPoints ) * m_pointStep;

        EnqueueLocked( m_curSlot, false );
        bQueued = true;
    }

    m_bFrameOpen = false;
    m_curSlot = NO_SLOT;

    return bQueued;
}

void LidarImpl::EnqueueLocked( int32_t slotIdx, bool bImu )
{
    const Event_t event{ slotIdx, bImu };

    if ( m_bStopDelivery || ( m_queueCount >= m_queue.size() ) )
    {
        DropEventLocked( event );   // stopping; a full ring cannot happen, one event per slot
        return;
    }
    m_queue[( m_queueHead + m_queueCount ) % m_queue.size()] = event;
    m_queueCount++;
    m_eventsQueued++;
}

void LidarImpl::DropEventLocked( const Event_t &event )
{
    if ( event.bImu )
    {
        ImuSlot_t &slot = m_imuSlots[event.slotIdx];
        if ( !slot.bFree )
        {
            slot.bFree = true;
            m_freeImuSlots.push_back( event.slotIdx );
        }
        m_imuSamplesDropped++;
    }
    else
    {
        ReleaseSlotLocked( event.slotIdx );
        m_framesDropped++;
    }
}

void LidarImpl::DeliveryLoop()
{
    std::unique_lock<std::mutex> lock( m_lock );

    while ( true )
    {
        m_cv.wait( lock, [this]() { return m_bStopDelivery || ( 0U < m_queueCount ); } );
        if ( m_bStopDelivery )
        {
            break;   // Stop(): StopDelivery() drops the events still queued
        }

        const Event_t event = m_queue[m_queueHead];
        m_queueHead = ( m_queueHead + 1U ) % m_queue.size();
        m_queueCount--;

        const uint32_t slot = event.bImu ? m_imuSlot : m_pointsSlot;
        NodeFrameDescriptor frameDesc( slot + 1U );
        if ( event.bImu )
        {
            (void) frameDesc.SetBuffer( slot, *m_imuSlots[event.slotIdx].pImu );
            m_imuSamplesPublished++;
        }
        else
        {
            (void) frameDesc.SetBuffer( slot, *m_slots[event.slotIdx].pDesc );
            m_framesPublished++;
        }

        lock.unlock();
        try
        {
            QCNodeEventInfo_t info( frameDesc, m_nodeId, QC_STATUS_OK, m_state.load() );
            m_callback( info );
        }
        catch ( const std::exception &e )
        {
            QC_ERROR( "Lidar event callback threw: %s", e.what() );
        }
        catch ( ... )
        {
            QC_ERROR( "Lidar event callback threw" );
        }
        lock.lock();
        m_eventsQueued--;
    }
}

void LidarImpl::StopDelivery()
{
    {
        std::lock_guard<std::mutex> lock( m_lock );
        m_bStopDelivery = true;
    }
    m_cv.notify_all();
    if ( m_deliveryThread.joinable() )
    {
        m_deliveryThread.join();
    }
    m_deliveryThreadId = std::thread::id();

    // Not delivered: the buffers go back to the pools, counted as dropped.
    std::lock_guard<std::mutex> lock( m_lock );
    while ( 0U < m_queueCount )
    {
        DropEventLocked( m_queue[m_queueHead] );
        m_queueHead = ( m_queueHead + 1U ) % m_queue.size();
        m_queueCount--;
    }
    m_queueHead = 0U;
    m_eventsQueued = 0U;
}

void LidarImpl::ReleaseSlotLocked( int32_t slotIdx )
{
    OutputSlot_t &slot = m_slots[slotIdx];
    if ( !slot.bFree )
    {
        slot.bFree = true;
        ResetFrame( slot );
        m_freeSlots.push_back( slotIdx );
    }
}

void LidarImpl::DiscardOpenFrameLocked()
{
    if ( m_bFrameOpen && ( NO_SLOT != m_curSlot ) )
    {
        ReleaseSlotLocked( m_curSlot );
    }
    m_bFrameOpen = false;
    m_curSlot = NO_SLOT;
}

}   // namespace Node
}   // namespace QC
