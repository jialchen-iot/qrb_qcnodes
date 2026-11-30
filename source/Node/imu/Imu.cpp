// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "QC/Node/Imu.hpp"
#include "ImuImpl.hpp"

namespace QC
{
namespace Node
{

// Register the IMU node with QCNodeFactory at static-initialization time.
const NodeRegistrar<Imu> g_registerImu{ QC_NODE_TYPE_IMU };

Imu::Imu()
    : m_configIfs( m_logger ),
      m_monitorIfs( m_logger ),
      m_pImpl( std::make_unique<ImuImpl>( m_nodeId, m_logger, m_monitorIfs ) )
{}

Imu::~Imu() = default;

QCStatus_e Imu::Initialize( QCNodeInit_t &config )
{
    QCStatus_e status = QC_STATUS_OK;
    std::string errors;

    if ( QC_OBJECT_STATE_INITIAL != m_pImpl->GetState() )
    {
        status = QC_STATUS_BAD_STATE;
    }
    else
    {
        status = m_configIfs.VerifyAndSet( config.config, errors );
        if ( QC_STATUS_OK != status )
        {
            QC_ERROR( "Config error: %s", errors.c_str() );
        }
    }

    if ( QC_STATUS_OK == status )
    {
        status = NodeBase::Init( m_configIfs.Get().nodeId );
    }

    if ( QC_STATUS_OK == status )
    {
        status = m_pImpl->Initialize( m_configIfs.GetConfig(), config.callback, config.buffers );
        if ( QC_STATUS_OK != status )
        {
            (void) NodeBase::DeInitialize();
        }
    }

    return status;
}

QCStatus_e Imu::Start()
{
    return m_pImpl->Start();
}

QCStatus_e Imu::ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frameDesc )
{
    return m_pImpl->ReleaseFrame( frameDesc );
}

QCStatus_e Imu::Stop()
{
    return m_pImpl->Stop();
}

QCStatus_e Imu::DeInitialize()
{
    QCStatus_e status = m_pImpl->DeInitialize();

    if ( QC_STATUS_OK == status )
    {
        status = NodeBase::DeInitialize();
    }

    return status;
}

QCObjectState_e Imu::GetState()
{
    return m_pImpl->GetState();
}

QCNodeConfigIfs &Imu::GetConfigurationIfs()
{
    return m_configIfs;
}

QCNodeMonitoringIfs &Imu::GetMonitoringIfs()
{
    return m_monitorIfs;
}

}   // namespace Node
}   // namespace QC
