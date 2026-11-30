// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "QC/Node/Imu.hpp"

#include <cstring>

namespace QC
{
namespace Node
{

ImuMonitoring::ImuMonitoring( Logger &logger ) : m_data(), m_logger( logger )
{
    Reset();
}

QCStatus_e ImuMonitoring::VerifyAndSet( const std::string config, std::string &errors )
{
    (void) config;
    (void) errors;
    return QC_STATUS_OK;
}

QCStatus_e ImuMonitoring::GetOptions( std::string &options )
{
    options = "";
    return QC_STATUS_OK;
}

void ImuMonitoring::OnSample( uint64_t timestampNs )
{
    m_sampleCount++;
    m_lastTimestampNs = timestampNs;
}

void ImuMonitoring::Reset()
{
    m_sampleCount = 0;
    m_dropCount = 0;
    m_lostCount = 0;
    m_timeoutCount = 0;
    m_errorCount = 0;
    m_lastTimestampNs = 0;
    Snapshot();
}

void ImuMonitoring::Snapshot()
{
    m_data.sampleCount = m_sampleCount;
    m_data.dropCount = m_dropCount;
    m_data.lostCount = m_lostCount;
    m_data.timeoutCount = m_timeoutCount;
    m_data.errorCount = m_errorCount;
    m_data.lastTimestampNs = m_lastTimestampNs;
}

const QCNodeMonitoringBase_t &ImuMonitoring::Get()
{
    Snapshot();
    return m_data;
}

uint32_t ImuMonitoring::GetMaximalSize()
{
    return static_cast<uint32_t>( sizeof( ImuMonitor_t ) );
}

uint32_t ImuMonitoring::GetCurrentSize()
{
    return static_cast<uint32_t>( sizeof( ImuMonitor_t ) );
}

QCStatus_e ImuMonitoring::Place( void *ptr, uint32_t &size )
{
    QCStatus_e status = QC_STATUS_OK;

    if ( nullptr == ptr )
    {
        status = QC_STATUS_BAD_ARGUMENTS;
    }
    else if ( size < sizeof( ImuMonitor_t ) )
    {
        size = static_cast<uint32_t>( sizeof( ImuMonitor_t ) );
        status = QC_STATUS_OUT_OF_BOUND;
    }
    else
    {
        Snapshot();
        (void) memcpy( ptr, &m_data, sizeof( ImuMonitor_t ) );
        size = static_cast<uint32_t>( sizeof( ImuMonitor_t ) );
    }

    return status;
}

}   // namespace Node
}   // namespace QC
