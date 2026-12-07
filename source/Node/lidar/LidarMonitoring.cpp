// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "QC/Node/Lidar.hpp"
#include "LidarImpl.hpp"

#include <cstring>

namespace QC
{
namespace Node
{

LidarMonitoring::LidarMonitoring( Logger &logger, LidarImpl *&pImpl )
    : m_data{}, m_logger( logger ), m_pImpl( pImpl )
{}

QCStatus_e LidarMonitoring::VerifyAndSet( const std::string /*config*/, std::string & /*errors*/ )
{
    return QC_STATUS_OK;
}

QCStatus_e LidarMonitoring::GetOptions( std::string &options )
{
    DataTree dt;
    dt.Set<std::string>( "packetsReceived", "Packets accepted while running" );
    dt.Set<std::string>( "framesPublished", "Frames published" );
    dt.Set<std::string>( "framesDropped", "Frames dropped, the consumer held every buffer" );
    dt.Set<std::string>( "pointsDropped", "Points dropped, a frame overflowed its buffer" );
    dt.Set<std::string>( "deviceState", "0 unknown, 1 connected, 2 streaming, 3 config failed" );
    dt.Set<std::string>( "deviceConfigErrors", "Device configuration failures" );
    dt.Set<std::string>( "imuSamplesReceived", "Built-in IMU samples received while running" );
    dt.Set<std::string>( "imuSamplesPublished", "IMU samples published" );
    dt.Set<std::string>( "imuSamplesDropped",
                         "IMU samples lost because the consumer held every IMU buffer" );
    dt.Set<std::string>( "eventsQueued", "Events waiting for the callback or in it" );
    options = dt.Dump();
    return QC_STATUS_OK;
}

const QCNodeMonitoringBase_t &LidarMonitoring::Get()
{
    if ( nullptr != m_pImpl )
    {
        m_pImpl->GetMonitorData( m_data );
    }
    return m_data;
}

uint32_t LidarMonitoring::GetMaximalSize()
{
    return sizeof( LidarMonitor_t );
}

uint32_t LidarMonitoring::GetCurrentSize()
{
    return sizeof( LidarMonitor_t );
}

QCStatus_e LidarMonitoring::Place( void *ptr, uint32_t &size )
{
    QCStatus_e status = QC_STATUS_OK;

    if ( ptr == nullptr )
    {
        status = QC_STATUS_BAD_ARGUMENTS;
    }
    else if ( size < sizeof( LidarMonitor_t ) )
    {
        size = sizeof( LidarMonitor_t );
        status = QC_STATUS_OUT_OF_BOUND;
    }
    else
    {
        (void) Get();
        (void) memcpy( ptr, &m_data, sizeof( LidarMonitor_t ) );
        size = sizeof( LidarMonitor_t );
    }

    return status;
}

}   // namespace Node
}   // namespace QC
