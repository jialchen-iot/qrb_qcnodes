// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "QC/Node/Lidar.hpp"
#include "LidarImpl.hpp"

namespace QC
{
namespace Node
{

// Register the Lidar node with QCNodeFactory at static-initialization time.
const NodeRegistrar<Lidar> g_registerLidar{ QC_NODE_TYPE_LIDAR };

Lidar::Lidar() : Lidar( &Library::CreateLidarDriver ) {}

Lidar::Lidar( DriverFactory_t factory )
    : m_pImpl( new LidarImpl( m_nodeId, m_logger, std::move( factory ) ) ),
      m_configIfs( m_logger ),
      m_monitorIfs( m_logger, m_pImpl )
{}

Lidar::~Lidar()
{
    delete m_pImpl;
    m_pImpl = nullptr;
}

QCStatus_e Lidar::Initialize( QCNodeInit_t &config )
{
    if ( m_pImpl->InCallback() )
    {
        QC_ERROR( "Lidar initialize called from the event callback" );
        return QC_STATUS_BAD_STATE;
    }
    std::lock_guard<std::mutex> lock( m_lifecycleMutex );
    return InitializeLocked( config );
}

QCStatus_e Lidar::InitializeLocked( QCNodeInit_t &config )
{
    QCStatus_e status = QC_STATUS_OK;
    std::string errors;
    bool bNodeBaseInitDone = false;

    if ( QC_OBJECT_STATE_INITIAL != m_pImpl->GetState() )
    {
        return QC_STATUS_BAD_STATE;
    }

    status = m_configIfs.VerifyAndSet( config.config, errors );
    if ( QC_STATUS_OK == status )
    {
        // With the level of the configuration: on a second Initialize() the logger of
        // NodeConfigBase is gone, released by DeInitialize().
        const LidarConfig_t &cfg = m_configIfs.GetLidarConfig();
        status = NodeBase::Init( cfg.nodeId, cfg.logLevel );
    }
    else
    {
        QC_ERROR( "Config error: %s", errors.c_str() );
    }

    if ( QC_STATUS_OK == status )
    {
        bNodeBaseInitDone = true;
        status = m_pImpl->Initialize( m_configIfs.GetLidarConfig(), config.callback,
                                      config.buffers );
    }

    if ( ( QC_STATUS_OK != status ) && bNodeBaseInitDone )
    {
        (void) NodeBase::DeInitialize();
    }

    return status;
}

QCStatus_e Lidar::DeInitialize()
{
    if ( m_pImpl->InCallback() )
    {
        QC_ERROR( "Lidar deinit called from the event callback" );
        return QC_STATUS_BAD_STATE;
    }
    std::lock_guard<std::mutex> lifecycleLock( m_lifecycleMutex );
    QCStatus_e status = QC_STATUS_OK;
    {
        // No ProcessFrameDescriptor() in flight: it may be returning a buffer.
        std::unique_lock<std::shared_mutex> lock( m_processMutex );
        status = m_pImpl->DeInitialize();
    }
    if ( QC_STATUS_OK == status )
    {
        status = NodeBase::DeInitialize();
    }
    else
    {
        QC_ERROR( "Lidar deinit failed due to wrong state: %d", m_pImpl->GetState() );
    }
    return status;
}

QCStatus_e Lidar::Start()
{
    if ( m_pImpl->InCallback() )
    {
        QC_ERROR( "Lidar start called from the event callback" );
        return QC_STATUS_BAD_STATE;
    }
    std::lock_guard<std::mutex> lock( m_lifecycleMutex );
    return m_pImpl->Start();
}

QCStatus_e Lidar::Stop()
{
    if ( m_pImpl->InCallback() )
    {
        // Joining the delivery thread from itself would dead-lock.
        QC_ERROR( "Lidar stop called from the event callback" );
        return QC_STATUS_BAD_STATE;
    }
    std::lock_guard<std::mutex> lifecycleLock( m_lifecycleMutex );
    // Joins the delivery thread first: a callback may be in ProcessFrameDescriptor().
    QCStatus_e status = m_pImpl->Stop();
    {
        // Wait for the calls already past the state check.
        std::unique_lock<std::shared_mutex> lock( m_processMutex );
    }
    return status;
}

QCStatus_e Lidar::ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frameDesc )
{
    // Shared: calls run concurrently with each other and the delivery thread, never with the end
    // of Stop() or with DeInitialize().
    std::shared_lock<std::shared_mutex> lock( m_processMutex );
    return m_pImpl->ProcessFrameDescriptor( frameDesc );
}

QCObjectState_e Lidar::GetState()
{
    return m_pImpl->GetState();
}

QCNodeConfigIfs &Lidar::GetConfigurationIfs()
{
    return m_configIfs;
}

QCNodeMonitoringIfs &Lidar::GetMonitoringIfs()
{
    return m_monitorIfs;
}

}   // namespace Node
}   // namespace QC
