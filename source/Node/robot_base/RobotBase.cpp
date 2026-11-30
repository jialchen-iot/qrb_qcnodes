// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "QC/Node/RobotBase.hpp"
#include "RobotBaseImpl.hpp"

#include <exception>
#include <new>

namespace QC
{
namespace Node
{

// Register the RobotBase node with QCNodeFactory at static-initialization time.
const NodeRegistrar<RobotBase> g_registerRobotBase{ QC_NODE_TYPE_ROBOT_BASE };

namespace
{

/**
 * Run @p fn, turning an exception into a status: no exception leaves a node API. Initialize() and
 * Start() allocate (the impl, the thread, the error strings); the cycle and the command path do
 * not.
 */
template<typename Fn>
QCStatus_e NoThrow( Logger &m_logger, const char *api, Fn fn )
{
    QCStatus_e status = QC_STATUS_FAIL;
    try
    {
        status = fn();
    }
    catch ( const std::bad_alloc & )
    {
        QC_ERROR( "%s: out of memory", api );
        status = QC_STATUS_NOMEM;
    }
    catch ( const std::exception &e )
    {
        QC_ERROR( "%s: %s", api, e.what() );
        status = QC_STATUS_FAIL;
    }
    return status;
}

}   // namespace

RobotBase::RobotBase()
    : m_configIfs( m_logger ),
      m_monitorIfs( m_logger ),
      m_state( QC_OBJECT_STATE_INITIAL ),
      m_stateThreadId( std::thread::id() )
{}

RobotBase::~RobotBase()
{
    // Join the state thread and release the driver before the members they use go away.
    m_pImpl.reset();
}

bool RobotBase::InCallback() const
{
    return std::this_thread::get_id() == m_stateThreadId.load();
}

QCStatus_e RobotBase::Initialize( QCNodeInit_t &config )
{
    return Initialize( config, nullptr );
}

QCStatus_e RobotBase::Initialize( QCNodeInit_t &config, std::unique_ptr<RobotBaseDriverIfs> driver )
{
    if ( InCallback() )
    {
        QC_ERROR( "RobotBase initialize called from the event callback" );
        return QC_STATUS_BAD_STATE;
    }
    std::lock_guard<std::mutex> lock( m_lifecycleMutex );
    return NoThrow( m_logger, "RobotBase initialize",
                    [&]() { return InitializeLocked( config, std::move( driver ) ); } );
}

QCStatus_e RobotBase::InitializeLocked( QCNodeInit_t &config,
                                        std::unique_ptr<RobotBaseDriverIfs> driver )
{
    QCStatus_e status = QC_STATUS_OK;
    std::string errors;
    bool bNodeBaseInitDone = false;

    if ( QC_OBJECT_STATE_INITIAL != m_state )
    {
        QC_ERROR( "RobotBase initialize failed due to wrong state: %d", m_state.load() );
        status = QC_STATUS_BAD_STATE;
    }
    else
    {
        m_state = QC_OBJECT_STATE_INITIALIZING;
        status = m_configIfs.VerifyAndSet( config.config, errors );
        if ( QC_STATUS_OK != status )
        {
            QC_ERROR( "Config error: %s", errors.c_str() );
        }
    }

    const RobotBaseConfig_t &cfg = static_cast<const RobotBaseConfig_t &>( m_configIfs.Get() );

    if ( QC_STATUS_OK == status )
    {
        // With the level of the configuration: on a second Initialize() the logger of
        // NodeConfigBase is gone, released by DeInitialize().
        status = NodeBase::Init( cfg.nodeId, cfg.logLevel );
        bNodeBaseInitDone = ( QC_STATUS_OK == status );
    }

    if ( ( QC_STATUS_OK == status ) && ( nullptr == driver ) )
    {
        driver = CreateRobotBaseDriver( cfg.driverType );
        if ( nullptr == driver )
        {
            std::string types;
            for ( const std::string &type : GetRobotBaseDriverTypes() )
            {
                types += ( types.empty() ? "" : ", " ) + type;
            }
            QC_ERROR( "unknown driver.type \"%s\", the drivers built in are: %s",
                      cfg.driverType.c_str(), types.empty() ? "none" : types.c_str() );
            status = QC_STATUS_BAD_ARGUMENTS;
        }
    }

    if ( QC_STATUS_OK == status )
    {
        std::vector<RobotBaseConfig::BufferInfo_t> bufferInfo;
        m_monitorIfs.Reset();
        m_pImpl = std::make_unique<RobotBaseImpl>( m_logger, m_monitorIfs );
        status = m_pImpl->Initialize( cfg, m_nodeId, config.callback, config.buffers,
                                      std::move( driver ), bufferInfo, errors );
        if ( QC_STATUS_OK != status )
        {
            QC_ERROR( "RobotBase initialize failed: %d %s", status, errors.c_str() );
            m_pImpl.reset();
        }
        else
        {
            m_configIfs.SetBuffers( bufferInfo );
            QC_INFO( "RobotBase initialized: driver %s, odom_frame %s, base_frame %s, "
                     "update_rate %u, publish_odom_tf %d",
                     cfg.driverType.c_str(), cfg.odomFrame.c_str(), cfg.baseFrame.c_str(),
                     cfg.updateRate, cfg.publishOdomTf );
        }
    }

    if ( QC_STATUS_OK == status )
    {
        m_state = QC_OBJECT_STATE_READY;
    }
    else
    {
        if ( bNodeBaseInitDone )
        {
            (void) NodeBase::DeInitialize();
        }
        if ( QC_OBJECT_STATE_INITIALIZING == m_state )
        {
            m_state = QC_OBJECT_STATE_INITIAL;
        }
    }

    return status;
}

QCStatus_e RobotBase::Start()
{
    if ( InCallback() )
    {
        QC_ERROR( "RobotBase start called from the event callback" );
        return QC_STATUS_BAD_STATE;
    }
    std::lock_guard<std::mutex> lock( m_lifecycleMutex );
    return NoThrow( m_logger, "RobotBase start", [&]() {
        QCStatus_e status = QC_STATUS_OK;
        if ( QC_OBJECT_STATE_READY == m_state )
        {
            m_state = QC_OBJECT_STATE_STARTING;
            try
            {
                status = m_pImpl->Start( m_stateThreadId );
            }
            catch ( ... )
            {
                m_state = QC_OBJECT_STATE_READY;   // std::thread failed: still ready
                throw;
            }
            m_state = ( QC_STATUS_OK == status ) ? QC_OBJECT_STATE_RUNNING : QC_OBJECT_STATE_READY;
        }
        else
        {
            QC_ERROR( "RobotBase start failed due to wrong state: %d", m_state.load() );
            status = QC_STATUS_BAD_STATE;
        }
        return status;
    } );
}

QCStatus_e RobotBase::ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frameDesc )
{
    QCStatus_e status = QC_STATUS_OK;

    // Shared: calls run concurrently with each other and the state thread, never with Stop() or
    // DeInitialize(). From the callback, Stop() is not waiting for the lock: it cannot run then.
    std::shared_lock<std::shared_mutex> lock( m_processMutex, std::defer_lock );
    QCObjectState_e state = m_state;
    if ( QC_OBJECT_STATE_STOPING == state )
    {
        // Stopping (e.g. a command sent from a last callback): drop it, as a ROS subscription
        // stops delivering when the node shuts down. A frame buffer returned now is taken back by
        // the next Start() or DeInitialize() all the same.
        return QC_STATUS_OK;
    }
    if ( ( QC_OBJECT_STATE_RUNNING == state ) || ( QC_OBJECT_STATE_READY == state ) )
    {
        lock.lock();
        // Stop() or DeInitialize() may have run while waiting for the lock.
        state = m_state;
        if ( QC_OBJECT_STATE_STOPING == state )
        {
            return QC_STATUS_OK;
        }
    }

    if ( ( QC_OBJECT_STATE_RUNNING == state ) || ( QC_OBJECT_STATE_READY == state ) )
    {
        // READY: frame buffers held over Stop() may come back; a command is refused.
        status = m_pImpl->ProcessFrameDescriptor( frameDesc, QC_OBJECT_STATE_RUNNING == state );
    }
    else
    {
        QC_ERROR( "RobotBase not initialized: %d", state );
        status = QC_STATUS_BAD_STATE;
    }

    return status;
}

QCStatus_e RobotBase::Stop()
{
    if ( InCallback() )
    {
        // Joining the state thread from itself would dead-lock.
        QC_ERROR( "RobotBase stop called from the event callback" );
        return QC_STATUS_BAD_STATE;
    }
    std::lock_guard<std::mutex> lifecycleLock( m_lifecycleMutex );
    QCStatus_e status = QC_STATUS_OK;

    if ( QC_OBJECT_STATE_RUNNING == m_state )
    {
        m_state = QC_OBJECT_STATE_STOPING;
        status = m_pImpl->Stop();
        m_stateThreadId = std::thread::id();
        {
            // Wait for the calls already past the state check.
            std::unique_lock<std::shared_mutex> lock( m_processMutex );
            m_state = QC_OBJECT_STATE_READY;
        }
    }
    else
    {
        QC_ERROR( "RobotBase stop failed due to wrong state: %d", m_state.load() );
        status = QC_STATUS_BAD_STATE;
    }

    return status;
}

QCStatus_e RobotBase::DeInitialize()
{
    if ( InCallback() )
    {
        QC_ERROR( "RobotBase deinit called from the event callback" );
        return QC_STATUS_BAD_STATE;
    }
    std::lock_guard<std::mutex> lifecycleLock( m_lifecycleMutex );
    QCStatus_e status = QC_STATUS_OK;

    if ( QC_OBJECT_STATE_READY == m_state )
    {
        {
            // No ProcessFrameDescriptor() in flight: it may be returning a frame buffer.
            std::unique_lock<std::shared_mutex> lock( m_processMutex );
            m_state = QC_OBJECT_STATE_DEINITIALIZING;
        }
        (void) m_pImpl->DeInitialize();
        m_pImpl.reset();
        m_configIfs.Reset();
        status = NodeBase::DeInitialize();
        m_state = QC_OBJECT_STATE_INITIAL;
    }
    else
    {
        QC_ERROR( "RobotBase deinit failed due to wrong state: %d", m_state.load() );
        status = QC_STATUS_BAD_STATE;
    }

    return status;
}

QCObjectState_e RobotBase::GetState()
{
    return m_state;
}

QCNodeConfigIfs &RobotBase::GetConfigurationIfs()
{
    return m_configIfs;
}

QCNodeMonitoringIfs &RobotBase::GetMonitoringIfs()
{
    return m_monitorIfs;
}

}   // namespace Node
}   // namespace QC
