// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "QC/Node/RobotBase.hpp"

#include <cstring>

namespace QC
{
namespace Node
{

namespace
{
/** The entries of RobotBaseMonitor_t after the base. */
constexpr uint32_t kNumEntries = 6;
}   // namespace

RobotBaseMonitoring::RobotBaseMonitoring( Logger &logger ) : m_snapshot{}, m_logger( logger ) {}

QCStatus_e RobotBaseMonitoring::VerifyAndSet( const std::string /*config*/,
                                              std::string & /*errors*/ )
{
    return QC_STATUS_OK;
}

QCStatus_e RobotBaseMonitoring::GetOptions( std::string &options )
{
    DataTree dt;
    dt.Set<std::string>( "cmdVelCount", "Velocity commands processed" );
    dt.Set<std::string>( "cmdVelTimeouts", "Zero commands sent after cmd_vel_timeout_ms" );
    dt.Set<std::string>( "updateCount", "State updates reported through the callback" );
    dt.Set<std::string>( "overrunCount", "Update cycles that did not fit in 1 / update_rate" );
    dt.Set<std::string>( "noBufferCount",
                         "Update cycles not reported, every frame buffer held by the application" );
    dt.Set<std::string>( "connected", "1 while the driver is connected" );
    options = dt.Dump();
    return QC_STATUS_OK;
}

RobotBaseMonitor_t RobotBaseMonitoring::Snapshot() const
{
    RobotBaseMonitor_t data{};
    data.numOfEntries = kNumEntries;
    data.cmdVelCount = m_cmdVelCount;
    data.cmdVelTimeouts = m_cmdVelTimeouts;
    data.updateCount = m_updateCount;
    data.overrunCount = m_overrunCount;
    data.noBufferCount = m_noBufferCount;
    data.connected = m_connected;
    return data;
}

const QCNodeMonitoringBase_t &RobotBaseMonitoring::Get()
{
    // The counters change on the node threads; the reference is to a copy, valid until the next
    // Get(). Place() is the thread-safe way to read them.
    std::lock_guard<std::mutex> lock( m_snapshotMutex );
    m_snapshot = Snapshot();
    return m_snapshot;
}

uint32_t RobotBaseMonitoring::GetMaximalSize()
{
    return sizeof( RobotBaseMonitor_t );
}

uint32_t RobotBaseMonitoring::GetCurrentSize()
{
    return sizeof( RobotBaseMonitor_t );
}

QCStatus_e RobotBaseMonitoring::Place( void *ptr, uint32_t &size )
{
    QCStatus_e status = QC_STATUS_OK;

    if ( nullptr == ptr )
    {
        status = QC_STATUS_BAD_ARGUMENTS;
    }
    else if ( size < sizeof( RobotBaseMonitor_t ) )
    {
        size = sizeof( RobotBaseMonitor_t );
        status = QC_STATUS_OUT_OF_BOUND;
    }
    else
    {
        RobotBaseMonitor_t data = Snapshot();
        (void) memcpy( ptr, &data, sizeof( RobotBaseMonitor_t ) );
        size = sizeof( RobotBaseMonitor_t );
    }

    return status;
}

void RobotBaseMonitoring::Reset()
{
    m_cmdVelCount = 0;
    m_cmdVelTimeouts = 0;
    m_updateCount = 0;
    m_overrunCount = 0;
    m_noBufferCount = 0;
    m_connected = 0;
}

}   // namespace Node
}   // namespace QC
