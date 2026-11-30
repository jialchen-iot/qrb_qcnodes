// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "RobotBaseImpl.hpp"
#include "QRB/Memory/Geometry/TwistDescriptor.hpp"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <set>

namespace QC
{
namespace Node
{

const char *const kRobotBaseCommonNames[ROBOT_BASE_BUFFER_COMMON_MAX] = {
        kRobotBaseCmdVelName, "odom", "tf", "battery_state" };

int RobotBaseCommonIndex( const std::string &name )
{
    int index = -1;
    for ( int i = 0; i < static_cast<int>( ROBOT_BASE_BUFFER_COMMON_MAX ); i++ )
    {
        if ( name == kRobotBaseCommonNames[i] )
        {
            index = i;
        }
    }
    return index;
}

RobotBaseImpl::RobotBaseImpl( Logger &logger, RobotBaseMonitoring &monitor )
    : m_logger( logger ),
      m_monitor( monitor )
{}

RobotBaseImpl::~RobotBaseImpl()
{
    (void) Stop();
    (void) DeInitialize();
}

QCStatus_e RobotBaseImpl::Initialize(
        const RobotBaseConfig_t &config, const QCNodeID_t &nodeId, QCNodeEventCallBack_t callback,
        std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers,
        std::unique_ptr<RobotBaseDriverIfs> driver,
        std::vector<RobotBaseConfig::BufferInfo_t> &bufferInfo, std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;

    m_config = config;
    m_nodeId = nodeId;
    m_callback = callback;
    m_bCmdVelActive = false;

    if ( nullptr == driver )
    {
        errors += "no driver, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    // The buffers first: a buffer missing or of the wrong type is a configuration error, refused
    // before the driver reaches the robot.
    if ( QC_STATUS_OK == status )
    {
        m_driver = std::move( driver );
        status = BindBuffers( buffers, bufferInfo, errors );
    }

    if ( QC_STATUS_OK == status )
    {
        DataTree driverConfig;
        std::string loadErrors;
        status = driverConfig.Load( m_config.driverConfig, loadErrors );
        if ( QC_STATUS_OK == status )
        {
            status = m_driver->Initialize( driverConfig, m_logger, errors );
        }
        else
        {
            errors += "invalid driver object: " + loadErrors + ", ";
        }
    }

    if ( QC_STATUS_OK == status )
    {
        m_monitor.SetConnected( true );
    }
    else
    {
        // A driver that failed Initialize() cleans up after itself, see RobotBaseDriverIfs.
        ClearBuffers();
        m_driver.reset();
    }

    return status;
}

QCStatus_e
RobotBaseImpl::BindBuffers( std::vector<std::reference_wrapper<QCBufferDescriptorBase_t>> &buffers,
                            std::vector<RobotBaseConfig::BufferInfo_t> &bufferInfo,
                            std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;
    const std::vector<std::string> extraNames = m_driver->GetExtraOutputNames();

    // The outputs, in a fixed order: the common ones, then the driver ones in the order listed;
    // their slots from globalBufferIdMap, the driver ones defaulting to the slots after the
    // common ones.
    m_outputs.clear();
    for ( uint32_t i = ROBOT_BASE_BUFFER_ODOM; i < ROBOT_BASE_BUFFER_COMMON_MAX; i++ )
    {
        if ( ( ROBOT_BASE_BUFFER_TF == i ) && !m_config.publishOdomTf )
        {
            continue;   // no tf output, no buffer needed
        }
        m_outputs.push_back( { kRobotBaseCommonNames[i], m_config.globalBufferIds[i], {} } );
    }
    for ( size_t i = 0; i < extraNames.size(); i++ )
    {
        if ( RobotBaseCommonIndex( extraNames[i] ) >= 0 )
        {
            errors += "the driver output " + extraNames[i] + " takes the name of a node output, ";
            status = QC_STATUS_BAD_ARGUMENTS;
        }
        uint32_t slot = ROBOT_BASE_BUFFER_COMMON_MAX + static_cast<uint32_t>( i );
        for ( const QCNodeBufferMapEntry_t &entry : m_config.extraGlobalBufferIds )
        {
            if ( entry.name == extraNames[i] )
            {
                slot = entry.globalBufferId;
            }
        }
        m_outputs.push_back( { extraNames[i], slot, {} } );
    }

    // Every globalBufferIdMap and outputBuffers name must be known, so that a typo is not ignored
    // silently.
    for ( const QCNodeBufferMapEntry_t &entry : m_config.extraGlobalBufferIds )
    {
        if ( extraNames.end() == std::find( extraNames.begin(), extraNames.end(), entry.name ) )
        {
            errors += "unknown globalBufferIdMap name " + entry.name + ", ";
            status = QC_STATUS_BAD_ARGUMENTS;
        }
    }
    for ( const RobotBaseOutputBuffers_t &entry : m_config.outputBuffers )
    {
        bool bKnown = false;
        for ( const Output_t &output : m_outputs )
        {
            bKnown = bKnown || ( output.name == entry.name );
        }
        if ( !bKnown )
        {
            errors += "outputBuffers names " + entry.name + ", not an output" +
                      ( ( "tf" == entry.name ) ? " without publish_odom_tf, " : ", " );
            status = QC_STATUS_BAD_ARGUMENTS;
        }
    }

    // Every buffer at a slot of its own, and the frame descriptor small.
    m_cmdVelSlot = m_config.globalBufferIds[ROBOT_BASE_BUFFER_CMD_VEL];
    m_odomSlot = m_config.globalBufferIds[ROBOT_BASE_BUFFER_ODOM];
    std::set<uint32_t> used = { m_cmdVelSlot };
    m_numSlots = m_cmdVelSlot + 1;
    for ( const Output_t &output : m_outputs )
    {
        if ( !used.insert( output.globalBufferId ).second )
        {
            errors += "the " + output.name + " slot " + std::to_string( output.globalBufferId ) +
                      " is used twice, ";
            status = QC_STATUS_BAD_ARGUMENTS;
        }
        m_numSlots = std::max( m_numSlots, output.globalBufferId + 1 );
    }
    if ( m_numSlots > kRobotBaseMaxSlot + 1 )
    {
        errors += "a slot is larger than " + std::to_string( kRobotBaseMaxSlot ) + ", ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    // The buffers of every output, from QCNodeInit_t::buffers.
    size_t numFrames = 0;
    for ( Output_t &output : m_outputs )
    {
        const RobotBaseOutputBuffers_t *pEntry = nullptr;
        for ( const RobotBaseOutputBuffers_t &entry : m_config.outputBuffers )
        {
            if ( entry.name == output.name )
            {
                pEntry = &entry;
            }
        }
        if ( nullptr == pEntry )
        {
            errors += "no outputBuffers for " + output.name + ", ";
            status = QC_STATUS_INVALID_BUF;
            continue;
        }
        numFrames = pEntry->bufferIds.size();   // the same for all, see RobotBaseConfig
        for ( uint32_t bufferId : pEntry->bufferIds )
        {
            if ( bufferId >= buffers.size() )
            {
                errors += "no buffer for " + output.name + " at QCNodeInit_t::buffers[" +
                          std::to_string( bufferId ) + "], ";
                status = QC_STATUS_INVALID_BUF;
            }
            else
            {
                output.buffers.push_back( &buffers[bufferId].get() );
            }
        }
    }

    // The typed outputs of every frame buffer.
    if ( QC_STATUS_OK == status )
    {
        m_frames.assign( numFrames, FrameBuffer_t{} );
        for ( uint32_t frame = 0; frame < numFrames; frame++ )
        {
            QCStatus_e frameStatus = BindFrameBuffer( frame, errors );
            if ( QC_STATUS_OK != frameStatus )
            {
                status = frameStatus;
            }
        }
    }

    if ( QC_STATUS_OK == status )
    {
        // The pool, every frame buffer free; and the reported frame descriptor.
        m_free.clear();
        m_free.reserve( numFrames );
        for ( uint32_t frame = 0; frame < numFrames; frame++ )
        {
            m_free.push_back( frame );
        }
        m_held.assign( numFrames, false );
        m_pFrame = std::make_unique<NodeFrameDescriptor>( m_numSlots );

        bufferInfo.clear();
        bufferInfo.push_back( { kRobotBaseCmdVelName, m_cmdVelSlot, true, 0 } );
        for ( const Output_t &output : m_outputs )
        {
            size_t payload = ( "tf" == output.name )
                                     ? QRB::Memory::TFMessageDescriptor_t::CalcBufferSize( 1 )
                                     : 0;
            bufferInfo.push_back( { output.name, output.globalBufferId, false, payload } );
        }
    }
    else
    {
        ClearBuffers();
    }

    return status;
}

QCStatus_e RobotBaseImpl::BindFrameBuffer( uint32_t frame, std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;
    FrameBuffer_t &fb = m_frames[frame];
    const std::string where = " of frame buffer " + std::to_string( frame );

    for ( const Output_t &output : m_outputs )
    {
        QCBufferDescriptorBase_t &buffer = *output.buffers[frame];
        if ( "odom" == output.name )
        {
            fb.pOdom = dynamic_cast<QRB::Memory::OdometryDescriptor_t *>( &buffer );
            if ( nullptr == fb.pOdom )
            {
                errors += "the odom buffer" + where + " is not an OdometryDescriptor_t, ";
                status = QC_STATUS_INVALID_BUF;
            }
        }
        else if ( "tf" == output.name )
        {
            fb.pTf = dynamic_cast<QRB::Memory::TFMessageDescriptor_t *>( &buffer );
            if ( nullptr == fb.pTf )
            {
                errors += "the tf buffer" + where + " is not a TFMessageDescriptor_t, ";
                status = QC_STATUS_INVALID_BUF;
            }
            else if ( ( nullptr == fb.pTf->pBuf ) || ( fb.pTf->offset > fb.pTf->size ) ||
                      ( fb.pTf->size - fb.pTf->offset <
                        QRB::Memory::TFMessageDescriptor_t::CalcBufferSize( 1 ) ) )
            {
                errors += "the tf buffer" + where + " cannot hold one TransformStamped_t, ";
                status = QC_STATUS_INVALID_BUF;
            }
            else if ( ( fb.pTf->allocatorType < QC::Memory::QC_MEMORY_ALLOCATOR_DMA ) ||
                      ( fb.pTf->allocatorType >= QC::Memory::QC_MEMORY_ALLOCATOR_LAST ) )
            {
                // The transforms are data in pBuf, not fields of the descriptor: they are in a
                // DMA buffer, which is what lets another process or a device read them.
                errors += "the tf buffer" + where + " is not a DMA buffer, ";
                status = QC_STATUS_INVALID_BUF;
            }
        }
        else if ( "battery_state" == output.name )
        {
            fb.pBattery = dynamic_cast<QRB::Memory::BatteryStateDescriptor_t *>( &buffer );
            if ( nullptr == fb.pBattery )
            {
                errors +=
                        "the battery_state buffer" + where + " is not a BatteryStateDescriptor_t, ";
                status = QC_STATUS_INVALID_BUF;
            }
        }
        else
        {
            fb.extras.push_back( buffer );   // checked by the driver
        }
    }

    if ( QC_STATUS_OK == status )
    {
        status = m_driver->CheckExtraOutputs( fb.extras, errors );
    }

    if ( QC_STATUS_OK == status )
    {
        // The parts of the outputs that stay the same from cycle to cycle.
        (void) fb.pOdom->frameId.Assign( m_config.odomFrame.c_str() );
        (void) fb.pOdom->childFrameId.Assign( m_config.baseFrame.c_str() );
        fb.pOdom->poseWithCovariance = QRB::Memory::PoseWithCovariance_t{};
        fb.pOdom->twistWithCovariance = QRB::Memory::TwistWithCovariance_t{};
        if ( nullptr != fb.pTf )
        {
            fb.pTf->transformCount = 1;
            fb.pTf->validSize = QRB::Memory::TFMessageDescriptor_t::CalcBufferSize( 1 );
            QRB::Memory::TransformStamped_t *pTransform = fb.pTf->GetTransformPtr( 0 );
            *pTransform = QRB::Memory::TransformStamped_t{};
            (void) pTransform->frameId.Assign( m_config.odomFrame.c_str() );
            (void) pTransform->childFrameId.Assign( m_config.baseFrame.c_str() );
        }
        (void) fb.pBattery->frameId.Assign( m_config.baseFrame.c_str() );
    }

    return status;
}

void RobotBaseImpl::ClearBuffers()
{
    m_outputs.clear();
    m_frames.clear();
    m_pFrame.reset();
    std::lock_guard<std::mutex> lock( m_poolMutex );
    m_free.clear();
    m_held.clear();
}

QCStatus_e RobotBaseImpl::Start( std::atomic<std::thread::id> &threadId )
{
    {
        std::lock_guard<std::mutex> lock( m_driverMutex );
        m_bCmdVelActive = false;
    }
    {
        std::lock_guard<std::mutex> lock( m_threadMutex );
        m_bStop = false;
    }
    // Hold m_threadMutex so that the thread waits for its id to be published.
    std::unique_lock<std::mutex> lock( m_threadMutex );
    m_thread = std::thread( &RobotBaseImpl::ThreadMain, this );
    threadId = m_thread.get_id();
    return QC_STATUS_OK;
}

QCStatus_e RobotBaseImpl::Stop()
{
    {
        std::lock_guard<std::mutex> lock( m_threadMutex );
        m_bStop = true;
    }
    m_threadCv.notify_all();
    if ( m_thread.joinable() )
    {
        m_thread.join();
    }
    return QC_STATUS_OK;
}

QCStatus_e RobotBaseImpl::DeInitialize()
{
    {
        std::lock_guard<std::mutex> lock( m_driverMutex );
        if ( nullptr != m_driver )
        {
            m_driver->DeInitialize();
            m_driver.reset();
            m_monitor.SetConnected( false );
        }
    }
    // The frame buffers the application still holds are taken back with the rest.
    ClearBuffers();
    return QC_STATUS_OK;
}

uint32_t RobotBaseImpl::FindFrameBuffer( const QCBufferDescriptorBase_t &desc ) const
{
    uint32_t frame = UINT32_MAX;
    // The odom output is the first one, see BindBuffers().
    const Output_t &odom = m_outputs[0];
    for ( uint32_t i = 0; i < odom.buffers.size(); i++ )
    {
        // The buffer itself, or a copy of its descriptor when it has data in pBuf, as the QCNode
        // Camera takes back a copy by its dmaHandle.
        const QCBufferDescriptorBase_t *pBuffer = odom.buffers[i];
        bool bSame = ( pBuffer == &desc ) ||
                     ( ( nullptr != pBuffer->pBuf ) && ( pBuffer->pBuf == desc.pBuf ) &&
                       ( pBuffer->dmaHandle == desc.dmaHandle ) );
        if ( bSame )
        {
            frame = i;
        }
    }
    return frame;
}

QCStatus_e RobotBaseImpl::ReleaseFrameBuffer( uint32_t frame )
{
    QCStatus_e status = QC_STATUS_OK;
    std::lock_guard<std::mutex> lock( m_poolMutex );
    if ( ( frame >= m_held.size() ) || !m_held[frame] )
    {
        status = QC_STATUS_ALREADY;   // not held: returned twice, or never reported
    }
    else
    {
        m_held[frame] = false;
        m_free.push_back( frame );   // reserved for all: no allocation
    }
    return status;
}

uint32_t RobotBaseImpl::AcquireFrameBuffer()
{
    uint32_t frame = UINT32_MAX;
    std::lock_guard<std::mutex> lock( m_poolMutex );
    if ( !m_free.empty() )
    {
        // The one returned first: in order, as the buffers of a ring.
        frame = m_free.front();
        m_free.erase( m_free.begin() );
        m_held[frame] = true;
    }
    return frame;
}

QCStatus_e RobotBaseImpl::ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frameDesc,
                                                  bool bRunning )
{
    QCStatus_e status = QC_STATUS_OK;
    bool bAny = false;

    // A velocity command at the cmd_vel slot. GetBuffer() returns a dummy descriptor if the slot
    // is out of range, in which case the dynamic_cast fails.
    const QRB::Memory::TwistDescriptor_t *pCmdVel =
            dynamic_cast<const QRB::Memory::TwistDescriptor_t *>(
                    &frameDesc.GetBuffer( m_cmdVelSlot ) );
    if ( nullptr != pCmdVel )
    {
        bAny = true;
        const QRB::Memory::Twist_t &twist = pCmdVel->twist;
        if ( !bRunning )
        {
            QC_ERROR( "a velocity command while the node does not run" );
            status = QC_STATUS_BAD_STATE;
        }
        else if ( !std::isfinite( twist.linear.x ) || !std::isfinite( twist.linear.y ) ||
                  !std::isfinite( twist.linear.z ) || !std::isfinite( twist.angular.x ) ||
                  !std::isfinite( twist.angular.y ) || !std::isfinite( twist.angular.z ) )
        {
            QC_ERROR( "a velocity command that is not finite" );
            status = QC_STATUS_BAD_ARGUMENTS;
        }
        else
        {
            std::lock_guard<std::mutex> lock( m_driverMutex );
            if ( nullptr != m_driver )
            {
                m_driver->SendCommand( twist );
                m_lastCmdVelTime = std::chrono::steady_clock::now();
                m_bCmdVelActive = true;
            }
            m_monitor.IncCmdVel();
        }
    }

    // A frame buffer returned: its odom buffer, at the odom slot, is the ticket. The other
    // slots of the frame are not looked at, so a host may pass back the frame it was given.
    QCBufferDescriptorBase_t &ticket = frameDesc.GetBuffer( m_odomSlot );
    if ( QC_BUFFER_TYPE_MAX != ticket.type )
    {
        bAny = true;
        const uint32_t returned = FindFrameBuffer( ticket );
        if ( UINT32_MAX == returned )
        {
            QC_ERROR( "the odom buffer at slot %u is not a frame buffer of the node", m_odomSlot );
            status = QC_STATUS_INVALID_BUF;
        }
        else
        {
            QCStatus_e releaseStatus = ReleaseFrameBuffer( returned );
            if ( QC_STATUS_OK != releaseStatus )
            {
                QC_ERROR( "frame buffer %u returned, but not held by the application", returned );
                status = releaseStatus;
            }
        }
    }

    if ( !bAny )
    {
        QC_ERROR( "the frame holds neither a command at slot %u nor an odom buffer at slot %u",
                  m_cmdVelSlot, m_odomSlot );
        status = QC_STATUS_INVALID_BUF;
    }

    return status;
}

void RobotBaseImpl::ThreadMain()
{
    {
        // Wait for Start() to publish the id of the thread, see Start().
        std::lock_guard<std::mutex> lock( m_threadMutex );
    }

    // Sleep to the next period, start over after an overrun, as rclcpp::Rate.
    const auto period = std::chrono::nanoseconds( 1000000000ULL / m_config.updateRate );

    {
        // Each run starts its odometry at the origin, on the thread of ReadState().
        std::lock_guard<std::mutex> lock( m_driverMutex );
        if ( nullptr != m_driver )
        {
            m_driver->ResetOdometry();
        }
    }
    auto next = std::chrono::steady_clock::now();

    std::unique_lock<std::mutex> lock( m_threadMutex );
    while ( !m_bStop )
    {
        lock.unlock();
        Update();
        lock.lock();

        next += period;
        auto now = std::chrono::steady_clock::now();
        if ( now > next )
        {
            m_monitor.IncOverrun();
            next = now;
        }
        (void) m_threadCv.wait_until( lock, next, [this]() { return m_bStop; } );
    }
}

uint64_t RobotBaseImpl::StampNow() const
{
    struct timespec ts = {};
    (void) clock_gettime( m_config.realtimeStamp ? CLOCK_REALTIME : CLOCK_MONOTONIC, &ts );
    return static_cast<uint64_t>( ts.tv_sec ) * 1000000000ULL + static_cast<uint64_t>( ts.tv_nsec );
}

// Under m_driverMutex.
void RobotBaseImpl::CheckCmdVelTimeout( std::chrono::steady_clock::time_point now )
{
    if ( ( 0 != m_config.cmdVelTimeoutMs ) && m_bCmdVelActive &&
         ( now - m_lastCmdVelTime > std::chrono::milliseconds( m_config.cmdVelTimeoutMs ) ) )
    {
        // Once per silence: a robot that stopped needs no new zero command until it moves again.
        QC_WARN( "no velocity command for %u ms, stopping the robot", m_config.cmdVelTimeoutMs );
        m_driver->SendCommand( QRB::Memory::Twist_t{} );
        m_bCmdVelActive = false;
        m_monitor.IncCmdVelTimeout();
    }
}

void RobotBaseImpl::Update()
{
    const uint64_t stampNs = StampNow();

    uint32_t frame = UINT32_MAX;
    {
        std::lock_guard<std::mutex> lock( m_driverMutex );
        if ( nullptr == m_driver )
        {
            return;   // deinitialized
        }
        // A free frame buffer, taken before ReadState() so that the driver writes the extra
        // outputs of this very cycle into it. None free: the cycle still reads the driver, so the
        // odometry goes on. Lock order: m_driverMutex, then m_poolMutex.
        frame = AcquireFrameBuffer();
        CheckCmdVelTimeout( std::chrono::steady_clock::now() );
        m_state = RobotBaseState_t{};
        m_driver->ReadState( stampNs, m_state );
        if ( UINT32_MAX != frame )
        {
            m_driver->WriteExtraOutputs( stampNs, m_frames[frame].extras );
        }
    }

    if ( UINT32_MAX == frame )
    {
        m_monitor.IncNoBuffer();
        return;
    }

    // Report outside m_driverMutex, so that the callback may send a velocity command. The pose and
    // twist of the driver go into the outputs as they are, the covariances stay zero (unknown).
    FrameBuffer_t &fb = m_frames[frame];
    fb.pOdom->timestampNs = stampNs;
    fb.pOdom->poseWithCovariance.pose = m_state.pose;
    fb.pOdom->twistWithCovariance.twist = m_state.twist;

    if ( nullptr != fb.pTf )
    {
        QRB::Memory::TransformStamped_t *pTransform = fb.pTf->GetTransformPtr( 0 );
        pTransform->timestampNs = stampNs;
        pTransform->transform.translation.x = m_state.pose.position.x;
        pTransform->transform.translation.y = m_state.pose.position.y;
        pTransform->transform.translation.z = m_state.pose.position.z;
        pTransform->transform.rotation = m_state.pose.orientation;
    }

    fb.pBattery->timestampNs = stampNs;
    fb.pBattery->state = m_state.battery;

    if ( nullptr != m_callback )
    {
        NodeFrameDescriptor &frameDesc = *m_pFrame;
        frameDesc.Clear();
        for ( const Output_t &output : m_outputs )
        {
            (void) frameDesc.SetBuffer( output.globalBufferId, *output.buffers[frame] );
        }

        // From here the frame buffer belongs to the application, until it returns it.
        QCNodeEventInfo_t info( frameDesc, m_nodeId, QC_STATUS_OK, QC_OBJECT_STATE_RUNNING );
        m_callback( info );
    }
    else
    {
        (void) ReleaseFrameBuffer( frame );   // nobody to hand it to
    }
    m_monitor.IncUpdate();
}

}   // namespace Node
}   // namespace QC
