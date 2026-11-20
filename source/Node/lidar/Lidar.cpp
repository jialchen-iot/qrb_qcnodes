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
        status = NodeBase::Init( m_configIfs.Get().nodeId );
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
    QCStatus_e status = m_pImpl->DeInitialize();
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
    return m_pImpl->Start();
}

QCStatus_e Lidar::Stop()
{
    return m_pImpl->Stop();
}

QCStatus_e Lidar::ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frameDesc )
{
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
