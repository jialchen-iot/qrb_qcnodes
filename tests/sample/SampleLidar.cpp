// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file SampleLidar.cpp
 * @brief Sample for the Lidar QCNode, runnable with QCNodeSampleApp (-t Lidar).
 *
 * The sample creates the Lidar node through QCNodeFactory with heap backed
 * PointCloudDescriptor_t output buffers and ImuDescriptor_t IMU buffers. Every
 * published frame is checked, printed every print_every frames and handed
 * straight back to the node from the event callback; so is every IMU sample,
 * printed every 20 * print_every samples. The node monitoring data is printed
 * at Stop().
 *
 * The defaults reproduce what livox_ros_driver2 (ROS 2) publishes with
 * msg_MID360_launch.py (xfer_format 1) on /livox/lidar and on /livox/imu: the
 * "livox_custom" (CustomMsg) point layout at 10 Hz and the IMU samples in g,
 * both in "livox_frame" and stamped with the LiDAR device time while it is
 * synced, else with the host time. point_format livox gives the PointCloud2
 * points of xfer_format 0 (rviz_MID360_launch.py) instead.
 *
 * Attributes:
 *   driver            : (optional) lidar driver, default livox
 *   sdk_config        : (optional) Livox-SDK2 configuration file, default
 *                       /etc/livox/MID360_config.json
 *   host_ip           : (optional) host IPv4 address given to the SDK, default none
 *   lidar_ip          : (optional) only use this device, default every device
 *   configure_device  : (optional) send lidar_configs to the device, default true
 *   apply_extrinsic   : (optional) apply extrinsic_parameter on the host, default true
 *   enable_imu        : (optional) enable the built-in IMU, default true
 *   point_format      : (optional) livox_custom (xfer_format 1) | livox (xfer_format 0),
 *                       default livox_custom
 *   timestamp_source  : (optional) auto | sensor | host, default auto
 *   frame_interval_ms : (optional) frame length, default 100
 *   frame_id          : (optional) default livox_frame
 *   imu_frame_id      : (optional) default livox_frame
 *   imu_accel_in_g    : (optional) acceleration in g as livox_ros_driver2, default true
 *   buffer_count      : (optional) output buffers, default 4
 *   max_points        : (optional) points per buffer, default 60000
 *   imu_buffer_count  : (optional) IMU output buffers, 0 to only count them, default 16
 *   print_every       : (optional) print one frame in N, default 10
 */

#include "QC/Node/Lidar.hpp"
#include "QC/sample/SampleIF.hpp"

#include <atomic>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

namespace QC
{
namespace sample
{

using namespace QC::Node;
using QRB::Memory::ImuDescriptor_t;
using QRB::Memory::PointCloudDescriptor_t;

class SampleLidar : public SampleIF
{
public:
    SampleLidar() = default;
    ~SampleLidar() = default;

    QCStatus_e Init( std::string name, SampleConfig_t &config ) override;
    QCStatus_e Start() override;
    QCStatus_e Stop() override;
    QCStatus_e Deinit() override;

private:
    /** @brief One heap backed output buffer. */
    struct HostCloud
    {
        std::vector<uint8_t> storage;
        PointCloudDescriptor_t desc;
    };

    void OnEvent( const QCNodeEventInfo_t &event );
    void OnCloud( PointCloudDescriptor_t &cloud );
    void OnImu( ImuDescriptor_t &imu );

private:
    std::unique_ptr<QCNodeIfs> m_node;
    std::vector<std::unique_ptr<HostCloud>> m_clouds;
    std::vector<std::unique_ptr<ImuDescriptor_t>> m_imus;
    uint32_t m_printEvery = 10;
    bool m_bImuAccelInG = true;
    std::atomic<uint64_t> m_frames{ 0 };
    std::atomic<uint64_t> m_points{ 0 };
    std::atomic<uint64_t> m_imuSamples{ 0 };
    std::atomic<uint32_t> m_errorCount{ 0 };
};

QCStatus_e SampleLidar::Init( std::string name, SampleConfig_t &config )
{
    QCStatus_e ret = SampleIF::Init( name, QC_NODE_TYPE_LIDAR );

    std::string pointFormat = Get( config, "point_format", "livox_custom" );
    uint32_t bufferCount = Get( config, "buffer_count", (uint32_t) 4 );
    uint32_t maxPoints = Get( config, "max_points", (uint32_t) 60000 );
    uint32_t imuBufferCount = Get( config, "imu_buffer_count", (uint32_t) 16 );
    m_printEvery = Get( config, "print_every", (uint32_t) 10 );
    if ( 0U == m_printEvery )
    {
        m_printEvery = 1U;
    }

    uint32_t pointStep = 0U;
    if ( "livox" == pointFormat )
    {
        pointStep = QCLidarPointStep( QC_LIDAR_POINT_LIVOX );
    }
    else if ( "livox_custom" == pointFormat )
    {
        pointStep = QCLidarPointStep( QC_LIDAR_POINT_LIVOX_CUSTOM );
    }

    if ( ( QC_STATUS_OK == ret ) && ( ( 0U == pointStep ) || ( 0U == bufferCount ) ) )
    {
        QC_ERROR( "invalid point_format %s or buffer_count %u", pointFormat.c_str(), bufferCount );
        ret = QC_STATUS_BAD_ARGUMENTS;
    }

    if ( QC_STATUS_OK == ret )
    {
        ret = QCNodeFactory::CreateNode( QC_NODE_TYPE_LIDAR, m_node );
        if ( QC_STATUS_OK != ret )
        {
            QC_ERROR( "failed to create the Lidar node: %d", ret );
        }
    }

    if ( QC_STATUS_OK == ret )
    {
        DataTree dt;
        std::vector<uint32_t> bufferIds;
        std::vector<uint32_t> imuBufferIds;
        QCNodeInit_t nodeInit;

        m_clouds.clear();
        for ( uint32_t i = 0; i < bufferCount; i++ )
        {
            std::unique_ptr<HostCloud> pCloud( new HostCloud() );
            pCloud->storage.assign( static_cast<size_t>( maxPoints ) * pointStep, 0U );
            pCloud->desc.name = "LidarPoints";
            pCloud->desc.pBuf = pCloud->storage.data();
            pCloud->desc.size = pCloud->storage.size();
            pCloud->desc.offset = 0U;
            pCloud->desc.validSize = 0U;
            bufferIds.push_back( static_cast<uint32_t>( nodeInit.buffers.size() ) );
            nodeInit.buffers.push_back( pCloud->desc );
            m_clouds.push_back( std::move( pCloud ) );
        }

        // One sample per descriptor; the node matches them by address.
        m_imus.clear();
        for ( uint32_t i = 0; i < imuBufferCount; i++ )
        {
            std::unique_ptr<ImuDescriptor_t> pImu( new ImuDescriptor_t() );
            pImu->name = "LidarImu";
            imuBufferIds.push_back( static_cast<uint32_t>( nodeInit.buffers.size() ) );
            nodeInit.buffers.push_back( *pImu );
            m_imus.push_back( std::move( pImu ) );
        }

        std::string frameId = Get( config, "frame_id", "livox_frame" );
        dt.Set<std::string>( "static.name", name );
        dt.Set<uint32_t>( "static.id", m_nodeId.id );
        dt.Set<std::string>( "static.driver", Get( config, "driver", "livox" ) );
        dt.Set<std::string>( "static.driverConfig.sdkConfigPath",
                             Get( config, "sdk_config", "/etc/livox/MID360_config.json" ) );
        std::string hostIp = Get( config, "host_ip", "" );
        if ( !hostIp.empty() )
        {
            dt.Set<std::string>( "static.driverConfig.hostIp", hostIp );
        }
        std::string lidarIp = Get( config, "lidar_ip", "" );
        if ( !lidarIp.empty() )
        {
            dt.Set<std::string>( "static.driverConfig.lidarIp", lidarIp );
        }
        dt.Set<bool>( "static.driverConfig.configureDevice",
                      Get( config, "configure_device", true ) );
        dt.Set<bool>( "static.driverConfig.applyExtrinsic", Get( config, "apply_extrinsic", true ) );
        dt.Set<bool>( "static.driverConfig.enableImu", Get( config, "enable_imu", true ) );
        dt.Set<std::string>( "static.frameMode", "time" );
        dt.Set<uint32_t>( "static.frameIntervalMs",
                          Get( config, "frame_interval_ms", (uint32_t) 100 ) );
        dt.Set<std::string>( "static.pointFormat", pointFormat );
        dt.Set<std::string>( "static.frameId", frameId );
        dt.Set<std::string>( "static.imuFrameId", Get( config, "imu_frame_id", "livox_frame" ) );
        m_bImuAccelInG = Get( config, "imu_accel_in_g", true );
        dt.Set<bool>( "static.imuAccelInG", m_bImuAccelInG );
        dt.Set<std::string>( "static.timestampSource", Get( config, "timestamp_source", "auto" ) );
        dt.Set<uint32_t>( "static.bufferIds", bufferIds );
        if ( !imuBufferIds.empty() )
        {
            dt.Set<uint32_t>( "static.imuBufferIds", imuBufferIds );
        }

        nodeInit.config = dt.Dump();
        nodeInit.callback = [this]( const QCNodeEventInfo_t &event ) { OnEvent( event ); };
        ret = m_node->Initialize( nodeInit );
        if ( QC_STATUS_OK != ret )
        {
            QC_ERROR( "failed to initialize the Lidar node: %d", ret );
        }
    }

    return ret;
}

void SampleLidar::OnEvent( const QCNodeEventInfo_t &event )
{
    // An event carries either an IMU sample or a point cloud.
    ImuDescriptor_t *pImu = dynamic_cast<ImuDescriptor_t *>(
            &event.frameDesc.GetBuffer( QC_NODE_LIDAR_IMU_BUFFER_ID ) );
    PointCloudDescriptor_t *pCloud = dynamic_cast<PointCloudDescriptor_t *>(
            &event.frameDesc.GetBuffer( QC_NODE_LIDAR_POINTS_BUFFER_ID ) );

    if ( nullptr != pImu )
    {
        OnImu( *pImu );
    }
    else if ( nullptr != pCloud )
    {
        OnCloud( *pCloud );
    }
    else
    {
        QC_ERROR( "event without a PointCloudDescriptor or an ImuDescriptor" );
        m_errorCount++;
    }
}

void SampleLidar::OnCloud( PointCloudDescriptor_t &cloud )
{
    uint64_t frame = m_frames++;
    m_points += cloud.width;

    if ( ( cloud.rowStep != cloud.width * cloud.pointStep ) ||
         ( cloud.validSize != cloud.rowStep ) )
    {
        QC_ERROR( "frame %" PRIu64 " inconsistent: width %u pointStep %u rowStep %u validSize %zu",
                  frame, cloud.width, cloud.pointStep, cloud.rowStep, cloud.validSize );
        m_errorCount++;
    }

    if ( 0U == ( frame % m_printEvery ) )
    {
        // x, y, z are consecutive float32 in every layout, find where they start.
        uint32_t xOffset = 0U;
        for ( uint32_t i = 0; i < cloud.numFields; i++ )
        {
            if ( 0 == std::strcmp( "x", cloud.fields[i].name.CStr() ) )
            {
                xOffset = cloud.fields[i].offset;
            }
        }
        float first[3] = { 0.0f, 0.0f, 0.0f };
        if ( 0U < cloud.width )
        {
            std::memcpy( first, static_cast<const uint8_t *>( cloud.GetDataPtr() ) + xOffset,
                         sizeof( first ) );
        }
        printf( "%s frame %" PRIu64 ": %u points, ts %" PRIu64 " ns, frame_id %s, "
                "first (%.3f, %.3f, %.3f)\n",
                m_name.c_str(), frame, cloud.width, cloud.timestampNs, cloud.frameId.CStr(),
                first[0], first[1], first[2] );
    }

    // Hand the buffer straight back; allowed from inside the callback.
    NodeFrameDescriptor frameDesc( 1 );
    (void) frameDesc.SetBuffer( QC_NODE_LIDAR_POINTS_BUFFER_ID, cloud );
    QCStatus_e ret = m_node->ProcessFrameDescriptor( frameDesc );
    if ( QC_STATUS_OK != ret )
    {
        QC_ERROR( "ProcessFrameDescriptor failed: %d", ret );
        m_errorCount++;
    }
}

void SampleLidar::OnImu( ImuDescriptor_t &imu )
{
    uint64_t sample = m_imuSamples++;

    if ( 0U == ( sample % ( 20U * m_printEvery ) ) )
    {
        printf( "%s imu %" PRIu64 ": ts %" PRIu64 " ns, frame_id %s, "
                "gyro (%.3f, %.3f, %.3f) rad/s, acc (%.3f, %.3f, %.3f) %s\n",
                m_name.c_str(), sample, imu.timestampNs, imu.frameId.CStr(),
                imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z,
                imu.linear_acceleration.x, imu.linear_acceleration.y,
                imu.linear_acceleration.z, m_bImuAccelInG ? "g" : "m/s^2" );
    }

    // Hand back the descriptor object itself, not a copy of it.
    NodeFrameDescriptor frameDesc( QC_NODE_LIDAR_IMU_BUFFER_ID + 1U );
    (void) frameDesc.SetBuffer( QC_NODE_LIDAR_IMU_BUFFER_ID, imu );
    QCStatus_e ret = m_node->ProcessFrameDescriptor( frameDesc );
    if ( QC_STATUS_OK != ret )
    {
        QC_ERROR( "ProcessFrameDescriptor (IMU) failed: %d", ret );
        m_errorCount++;
    }
}

QCStatus_e SampleLidar::Start()
{
    QCStatus_e ret = m_node->Start();
    if ( QC_STATUS_OK != ret )
    {
        QC_ERROR( "failed to start the Lidar node: %d", ret );
    }
    return ret;
}

QCStatus_e SampleLidar::Stop()
{
    QCStatus_e ret = m_node->Stop();
    if ( QC_STATUS_OK == ret )
    {
        LidarMonitor_t monitor{};
        uint32_t size = sizeof( monitor );
        if ( QC_STATUS_OK == m_node->GetMonitoringIfs().Place( &monitor, size ) )
        {
            printf( "%s: received %" PRIu64 " frames, %" PRIu64 " points, %" PRIu64
                    " IMU samples; %u sample errors\n",
                    m_name.c_str(), m_frames.load(), m_points.load(), m_imuSamples.load(),
                    m_errorCount.load() );
            printf( "%s node: %" PRIu64 " packets, %" PRIu64 " frames published, %" PRIu64
                    " frames dropped, %" PRIu64 " points dropped; IMU %" PRIu64
                    " received, %" PRIu64 " published, %" PRIu64
                    " dropped; device state %u, %u config errors\n",
                    m_name.c_str(), monitor.packetsReceived, monitor.framesPublished,
                    monitor.framesDropped, monitor.pointsDropped, monitor.imuSamplesReceived,
                    monitor.imuSamplesPublished, monitor.imuSamplesDropped, monitor.deviceState,
                    monitor.deviceConfigErrors );
        }
        if ( 0U != m_errorCount )
        {
            ret = QC_STATUS_FAIL;
        }
    }
    else
    {
        QC_ERROR( "failed to stop the Lidar node: %d", ret );
    }

    return ret;
}

QCStatus_e SampleLidar::Deinit()
{
    QCStatus_e ret = m_node->DeInitialize();
    m_node.reset();
    m_clouds.clear();
    m_imus.clear();
    return ret;
}

REGISTER_SAMPLE( Lidar, SampleLidar );

}   // namespace sample
}   // namespace QC
