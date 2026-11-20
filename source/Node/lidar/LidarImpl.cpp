// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "LidarImpl.hpp"

#include "QC/Node/NodeFrameDescriptor.hpp"

#include <cstring>
#include <time.h>

namespace QC
{
namespace Node
{

using QRB::Memory::PointCloudDescriptor_t;
using QRB::Memory::PointField_t;

namespace
{

uint64_t MonotonicNowNs()
{
    struct timespec ts;
    (void) clock_gettime( CLOCK_MONOTONIC, &ts );
    return static_cast<uint64_t>( ts.tv_sec ) * 1000000000ULL + static_cast<uint64_t>( ts.tv_nsec );
}

}   // namespace

uint32_t QCLidarPointStep( QCLidarPointFormat_e format )
{
    uint32_t step = 0U;
    switch ( format )
    {
        case QC_LIDAR_POINT_XYZI:
            step = 16U;
            break;
        case QC_LIDAR_POINT_XYZIT:
            step = 20U;
            break;
        case QC_LIDAR_POINT_XYZIRT:
            step = 24U;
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
      m_pointFormat( QC_LIDAR_POINT_XYZI ),
      m_timestampSource( QC_LIDAR_TIMESTAMP_HOST ),
      m_pointStep( 16U ),
      m_frameIntervalNs( 0U ),
      m_bFilterZeroPoints( true ),
      m_bFrameOpen( false ),
      m_curSlot( NO_SLOT ),
      m_frameStartNs( 0U ),
      m_packetsReceived( 0U ),
      m_framesPublished( 0U ),
      m_framesDropped( 0U ),
      m_pointsDropped( 0U ),
      m_deviceState( QC_LIDAR_DEVICE_UNKNOWN ),
      m_deviceConfigErrors( 0U )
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

void LidarImpl::SetLayout( PointCloudDescriptor_t &cloud ) const
{
    uint32_t n = 0U;
    cloud.fields[n++] = PointField_t( "x", 0U, QRB::Memory::POINT_FIELD_TYPE_FLOAT32 );
    cloud.fields[n++] = PointField_t( "y", 4U, QRB::Memory::POINT_FIELD_TYPE_FLOAT32 );
    cloud.fields[n++] = PointField_t( "z", 8U, QRB::Memory::POINT_FIELD_TYPE_FLOAT32 );
    cloud.fields[n++] = PointField_t( "intensity", 12U, QRB::Memory::POINT_FIELD_TYPE_FLOAT32 );
    if ( QC_LIDAR_POINT_XYZIT == m_pointFormat )
    {
        cloud.fields[n++] = PointField_t( "time", 16U, QRB::Memory::POINT_FIELD_TYPE_FLOAT32 );
    }
    else if ( QC_LIDAR_POINT_XYZIRT == m_pointFormat )
    {
        cloud.fields[n++] = PointField_t( "ring", 16U, QRB::Memory::POINT_FIELD_TYPE_UINT16 );
        cloud.fields[n++] = PointField_t( "time", 20U, QRB::Memory::POINT_FIELD_TYPE_FLOAT32 );
    }
    cloud.numFields = n;
    cloud.isBigEndian = false;
    cloud.pointStep = m_pointStep;
    cloud.height = 1U;
    cloud.width = 0U;
    cloud.rowStep = 0U;
    cloud.isDense = true;   // no NaN/Inf is ever written
    (void) cloud.frameId.Assign( m_frameId.c_str() );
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
            QC_ERROR( "bufferId %u out of range, %zu buffers given", bufferId, buffers.size() );
            status = QC_STATUS_OUT_OF_BOUND;
            break;
        }

        PointCloudDescriptor_t *pCloud =
                dynamic_cast<PointCloudDescriptor_t *>( &buffers[bufferId].get() );
        if ( nullptr == pCloud )
        {
            QC_ERROR( "buffer %u is not a PointCloudDescriptor", bufferId );
            status = QC_STATUS_INVALID_BUF;
            break;
        }
        if ( ( nullptr == pCloud->pBuf ) || ( pCloud->offset > pCloud->size ) ||
             ( ( pCloud->size - pCloud->offset ) < m_pointStep ) )
        {
            QC_ERROR( "buffer %u has no room for one %u byte point", bufferId, m_pointStep );
            status = QC_STATUS_INVALID_BUF;
            break;
        }
        for ( const OutputSlot_t &slot : m_slots )
        {
            if ( slot.pCloud->pBuf == pCloud->pBuf )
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

        OutputSlot_t slot;
        slot.pCloud = pCloud;
        slot.maxPoints = static_cast<uint32_t>( ( pCloud->size - pCloud->offset ) / m_pointStep );
        slot.numPoints = 0U;
        slot.bFree = true;
        m_slots.push_back( slot );
    }

    if ( QC_STATUS_OK == status )
    {
        for ( size_t i = 0; i < m_slots.size(); i++ )
        {
            SetLayout( *m_slots[i].pCloud );
            m_slots[i].pCloud->validSize = 0U;
            m_freeSlots.push_back( static_cast<int32_t>( i ) );
        }
    }
    else
    {
        m_slots.clear();
    }

    return status;
}

void LidarImpl::ReleaseDriver()
{
    if ( nullptr != m_pDriver )
    {
        // Joins the driver threads: no OnPacket()/OnDriverEvent() runs after this.
        m_pDriver->Uninit();
        m_pDriver->SetPacketCallback( nullptr );
        m_pDriver->SetEventCallback( nullptr );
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
    m_bFrameOpen = false;
    m_curSlot = NO_SLOT;
    m_packetsReceived = 0U;
    m_framesPublished = 0U;
    m_framesDropped = 0U;
    m_pointsDropped = 0U;
    m_deviceState = QC_LIDAR_DEVICE_UNKNOWN;
    m_deviceConfigErrors = 0U;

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
        m_pDriver->SetPacketCallback(
                [this]( const Library::LidarPacket_t &packet ) { OnPacket( packet ); } );
        m_pDriver->SetEventCallback(
                [this]( Library::LidarDriverEvent_e event, const char *detail ) {
                    OnDriverEvent( event, detail );
                } );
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
        QC_INFO( "Lidar initialized: driver %s, %zu output buffers, %u ms frames",
                 config.driver.c_str(), m_slots.size(), config.frameIntervalMs );
    }
    else
    {
        ReleaseDriver();
        m_slots.clear();
        m_freeSlots.clear();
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
    }

    status = m_pDriver->Start();
    if ( QC_STATUS_OK == status )
    {
        m_state = QC_OBJECT_STATE_RUNNING;
    }
    else
    {
        QC_ERROR( "lidar driver start failed: %d", status );
        m_state = QC_OBJECT_STATE_READY;
    }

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

    // Buffers may still come back after Stop(), so READY is accepted too.
    if ( ( QC_OBJECT_STATE_RUNNING != state ) && ( QC_OBJECT_STATE_READY != state ) )
    {
        QC_ERROR( "Lidar not in running or ready state: %d", state );
        return QC_STATUS_BAD_STATE;
    }

    QCBufferDescriptorBase_t &bufDesc = frameDesc.GetBuffer( QC_NODE_LIDAR_POINTS_BUFFER_ID );

    std::lock_guard<std::mutex> lock( m_lock );
    for ( size_t i = 0; i < m_slots.size(); i++ )
    {
        if ( ( nullptr != bufDesc.pBuf ) && ( m_slots[i].pCloud->pBuf == bufDesc.pBuf ) )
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

    if ( QC_STATUS_INVALID_BUF == status )
    {
        QC_ERROR( "buffer %p was not registered at Initialize()", bufDesc.pBuf );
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
    std::vector<int32_t> ready;

    if ( QC_OBJECT_STATE_RUNNING != m_state )
    {
        return;
    }

    {
        std::lock_guard<std::mutex> lock( m_lock );
        m_packetsReceived++;

        // Close the open frame when this packet falls outside its window. A
        // timestamp going backwards (time sync just locked or was lost) closes
        // it too, rather than stretching the frame indefinitely. In driver
        // frame mode the window is only an upper bound.
        if ( m_bFrameOpen && ( ( packet.timestampNs < m_frameStartNs ) ||
                               ( ( packet.timestampNs - m_frameStartNs ) >= m_frameIntervalNs ) ) )
        {
            CloseFrame( ready );
        }
    }

    // Publish before opening the next frame, so that a buffer the consumer
    // hands back from inside the callback is already free for it.
    for ( int32_t slotIdx : ready )
    {
        Publish( slotIdx );
    }
    ready.clear();

    {
        std::lock_guard<std::mutex> lock( m_lock );
        if ( QC_OBJECT_STATE_RUNNING != m_state )
        {
            return;   // stopped while publishing
        }
        if ( !m_bFrameOpen )
        {
            OpenFrame( packet.timestampNs );
        }
        AppendPoints( packet );
        if ( ( QC_LIDAR_FRAME_MODE_DRIVER == m_frameMode ) && packet.bFrameEnd )
        {
            CloseFrame( ready );
        }
    }

    for ( int32_t slotIdx : ready )
    {
        Publish( slotIdx );
    }
}

void LidarImpl::OpenFrame( uint64_t sensorTimestampNs )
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
    slot.pCloud->timestampNs = ( QC_LIDAR_TIMESTAMP_SENSOR == m_timestampSource )
                                       ? sensorTimestampNs
                                       : MonotonicNowNs();
}

void LidarImpl::AppendPoints( const Library::LidarPacket_t &packet )
{
    if ( NO_SLOT == m_curSlot )
    {
        return;
    }

    OutputSlot_t &slot = m_slots[m_curSlot];
    uint8_t *pOut = static_cast<uint8_t *>( slot.pCloud->GetDataPtr() );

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
        float xyzi[4] = { pt.x, pt.y, pt.z, pt.intensity };
        std::memcpy( pRow, xyzi, sizeof( xyzi ) );

        if ( QC_LIDAR_POINT_XYZI != m_pointFormat )
        {
            // packet.timestampNs >= m_frameStartNs, OnPacket() closes the frame otherwise.
            uint64_t tNs = ( packet.timestampNs - m_frameStartNs ) + pt.offsetNs;
            float t = static_cast<float>( static_cast<double>( tNs ) * 1e-9 );
            if ( QC_LIDAR_POINT_XYZIT == m_pointFormat )
            {
                std::memcpy( pRow + 16, &t, sizeof( t ) );
            }
            else
            {
                const uint16_t pad = 0U;
                std::memcpy( pRow + 16, &pt.ring, sizeof( pt.ring ) );
                std::memcpy( pRow + 18, &pad, sizeof( pad ) );
                std::memcpy( pRow + 20, &t, sizeof( t ) );
            }
        }
        slot.numPoints++;
    }
}

void LidarImpl::CloseFrame( std::vector<int32_t> &ready )
{
    if ( NO_SLOT != m_curSlot )
    {
        OutputSlot_t &slot = m_slots[m_curSlot];
        PointCloudDescriptor_t *pCloud = slot.pCloud;

        pCloud->height = 1U;
        pCloud->width = slot.numPoints;
        pCloud->rowStep = slot.numPoints * m_pointStep;
        pCloud->validSize = static_cast<size_t>( pCloud->rowStep );

        ready.push_back( m_curSlot );
    }

    m_bFrameOpen = false;
    m_curSlot = NO_SLOT;
}

void LidarImpl::Publish( int32_t slotIdx )
{
    NodeFrameDescriptor frameDesc( 1 );
    OutputSlot_t &slot = m_slots[slotIdx];

    if ( QC_OBJECT_STATE_RUNNING != m_state )
    {
        std::lock_guard<std::mutex> lock( m_lock );
        ReleaseSlotLocked( slotIdx );
        return;
    }

    (void) frameDesc.SetBuffer( QC_NODE_LIDAR_POINTS_BUFFER_ID, *slot.pCloud );

    {
        std::lock_guard<std::mutex> lock( m_lock );
        m_framesPublished++;
    }

    QCNodeEventInfo_t info( frameDesc, m_nodeId, QC_STATUS_OK, m_state.load() );
    m_callback( info );
}

void LidarImpl::ReleaseSlotLocked( int32_t slotIdx )
{
    OutputSlot_t &slot = m_slots[slotIdx];
    if ( !slot.bFree )
    {
        slot.bFree = true;
        slot.numPoints = 0U;
        slot.pCloud->width = 0U;
        slot.pCloud->rowStep = 0U;
        slot.pCloud->validSize = 0U;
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
