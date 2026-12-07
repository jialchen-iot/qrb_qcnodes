// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file SampleLidar.cpp
 * @brief Sample for the Lidar QCNode, runnable with QCNodeSampleApp (-t Lidar).
 *
 * The sample creates the Lidar node through QCNodeFactory with heap backed
 * output buffers, Vendor::Livox::CustomMsgDescriptor_t for point_format
 * livox_custom and PointCloudDescriptor_t for livox, and ImuDescriptor_t IMU
 * buffers. Every published frame is checked and printed every print_every
 * frames, every IMU sample printed every 20 * print_every samples. The node
 * monitoring data is printed at Stop().
 *
 * With lidar_topic, the sample publishes each point cloud on that DataBroker
 * topic as a std::shared_ptr<QCBufferDescriptorBase_t> referring to the node
 * buffer itself (CustomMsgDescriptor_t or PointCloudDescriptor_t, no copy): the
 * deleter returns the buffer to the node once the last subscriber lets go, as
 * the RobotBase sample. A slow subscriber holds buffers; once it holds them
 * all, the node drops frames (framesDropped). Without it, the buffer goes back
 * at the end of the callback. With imu_topic, it publishes a copy of each IMU
 * sample (ImuDescriptor_t), as the Imu sample, and returns the sample at once.
 *
 * The defaults reproduce what livox_ros_driver2 (ROS 2) publishes with
 * msg_MID360_launch.py (xfer_format 1) on /livox/lidar and on /livox/imu: the
 * "livox_custom" (CustomMsg) point cloud at 10 Hz and the IMU samples in g,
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
 *   lidar_topic       : (optional) DataBroker topic of the point clouds, default "" (no
 *                       publish), e.g. /livox/lidar
 *   imu_topic         : (optional) DataBroker topic of the IMU samples, default "" (no
 *                       publish), e.g. /livox/imu
 *   log_level         : (optional) node log level: VERBOSE, DEBUG, INFO, WARN, ERROR (default)
 *
 * Example, publishing as livox_ros_driver2 (msg_MID360_launch.py):
 *   ./bin/qcrun ./bin/QCNodeSampleApp -n lidar0 -t Lidar -k lidar_topic -v /livox/lidar
 *       -k imu_topic -v /livox/imu
 */

#include "QC/Node/Lidar.hpp"
#include "QC/sample/SampleIF.hpp"

#include <atomic>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace QC
{
namespace sample
{

using namespace QC::Node;
using QRB::Memory::ImuDescriptor_t;
using QRB::Memory::PointCloudDescriptor_t;
using QRB::Memory::Vendor::Livox::CustomMsgDescriptor_t;
using QRB::Memory::Vendor::Livox::CustomPoint_t;

/**
 * @brief What the sample publishes over the DataBroker, as the Imu sample: a point cloud
 *        descriptor of the node, returned to it by the deleter, or a copy of an IMU sample.
 */
typedef std::shared_ptr<QCBufferDescriptorBase_t> DescriptorRef_t;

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
    /** @brief One heap backed output buffer; pDesc is custom or cloud, as point_format. */
    struct HostCloud
    {
        std::vector<uint8_t> storage;
        CustomMsgDescriptor_t custom;
        PointCloudDescriptor_t cloud;
        QC::Memory::BufferDescriptor_t *pDesc = nullptr;
    };

    /**
     * @brief The point cloud buffers and the node they return to, shared with every message
     *        that holds one: a subscriber may let go after Deinit(), when there is no node to
     *        return to, and the buffers must outlive it.
     */
    struct Pool_t
    {
        std::mutex mutex;
        QCNodeIfs *pNode = nullptr;   // null once deinitialized
        std::vector<std::unique_ptr<HostCloud>> clouds;
        std::atomic<uint32_t> errors{ 0 };
    };

    void OnEvent( const QCNodeEventInfo_t &event );
    void OnCustomMsg( CustomMsgDescriptor_t &msg );
    void OnCloud( PointCloudDescriptor_t &cloud );
    void PublishPoints( QCBufferDescriptorBase_t &desc );
    static void ReturnPoints( Pool_t &pool, QCBufferDescriptorBase_t &desc );
    void OnImu( ImuDescriptor_t &imu );

private:
    std::unique_ptr<QCNodeIfs> m_node;
    std::shared_ptr<Pool_t> m_pool = std::make_shared<Pool_t>();
    std::vector<std::unique_ptr<ImuDescriptor_t>> m_imus;
    DataPublisher<DescriptorRef_t> m_lidarPub;
    DataPublisher<DescriptorRef_t> m_imuPub;
    bool m_bLidarPub = false;
    bool m_bImuPub = false;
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

    const std::string lidarTopic = Get( config, "lidar_topic", "" );
    if ( ( QC_STATUS_OK == ret ) && ( false == lidarTopic.empty() ) )
    {
        ret = m_lidarPub.Init( name, lidarTopic );
        m_bLidarPub = ( QC_STATUS_OK == ret );
    }
    const std::string imuTopic = Get( config, "imu_topic", "" );
    if ( ( QC_STATUS_OK == ret ) && ( false == imuTopic.empty() ) )
    {
        ret = m_imuPub.Init( name, imuTopic );
        m_bImuPub = ( QC_STATUS_OK == ret );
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

        m_pool->clouds.clear();
        for ( uint32_t i = 0; i < bufferCount; i++ )
        {
            std::unique_ptr<HostCloud> pCloud( new HostCloud() );
            pCloud->storage.assign( static_cast<size_t>( maxPoints ) * pointStep, 0U );
            if ( "livox_custom" == pointFormat )
            {
                pCloud->pDesc = &pCloud->custom;
            }
            else
            {
                pCloud->pDesc = &pCloud->cloud;
            }
            (void) pCloud->pDesc->name.Assign( "LidarPoints" );
            pCloud->pDesc->pBuf = pCloud->storage.data();
            pCloud->pDesc->size = pCloud->storage.size();
            pCloud->pDesc->offset = 0U;
            pCloud->pDesc->validSize = 0U;
            bufferIds.push_back( static_cast<uint32_t>( nodeInit.buffers.size() ) );
            nodeInit.buffers.push_back( *pCloud->pDesc );
            m_pool->clouds.push_back( std::move( pCloud ) );
        }

        // One sample per descriptor; the node matches them by address.
        m_imus.clear();
        for ( uint32_t i = 0; i < imuBufferCount; i++ )
        {
            std::unique_ptr<ImuDescriptor_t> pImu( new ImuDescriptor_t() );
            (void) pImu->name.Assign( "LidarImu" );
            imuBufferIds.push_back( static_cast<uint32_t>( nodeInit.buffers.size() ) );
            nodeInit.buffers.push_back( *pImu );
            m_imus.push_back( std::move( pImu ) );
        }

        std::string frameId = Get( config, "frame_id", "livox_frame" );
        dt.Set<std::string>( "static.name", name );
        dt.Set<uint32_t>( "static.id", m_nodeId.id );
        dt.Set<std::string>( "static.logLevel", Get( config, "log_level", "ERROR" ) );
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
        // outputBuffers as the RobotBase sample; globalBufferIdMap is left at lidar 0, imu 1.
        std::vector<DataTree> outputs( 1 );
        outputs[0].Set<std::string>( "name", "lidar" );
        outputs[0].Set<uint32_t>( "bufferIds", bufferIds );
        if ( !imuBufferIds.empty() )
        {
            DataTree imuOutput;
            imuOutput.Set<std::string>( "name", "imu" );
            imuOutput.Set<uint32_t>( "bufferIds", imuBufferIds );
            outputs.push_back( imuOutput );
        }
        dt.Set( "static.outputBuffers", outputs );

        nodeInit.config = dt.Dump();
        nodeInit.callback = [this]( const QCNodeEventInfo_t &event ) { OnEvent( event ); };
        ret = m_node->Initialize( nodeInit );
        if ( QC_STATUS_OK == ret )
        {
            std::lock_guard<std::mutex> lock( m_pool->mutex );
            m_pool->pNode = m_node.get();
        }
        else
        {
            QC_ERROR( "failed to initialize the Lidar node: %d", ret );
        }
    }

    return ret;
}

void SampleLidar::OnEvent( const QCNodeEventInfo_t &event )
{
    // An event carries either an IMU sample or a point cloud.
    QCBufferDescriptorBase_t &points = event.frameDesc.GetBuffer( QC_NODE_LIDAR_POINTS_BUFFER_ID );
    ImuDescriptor_t *pImu = dynamic_cast<ImuDescriptor_t *>(
            &event.frameDesc.GetBuffer( QC_NODE_LIDAR_IMU_BUFFER_ID ) );
    CustomMsgDescriptor_t *pMsg = dynamic_cast<CustomMsgDescriptor_t *>( &points );
    PointCloudDescriptor_t *pCloud = dynamic_cast<PointCloudDescriptor_t *>( &points );

    if ( nullptr != pImu )
    {
        OnImu( *pImu );
    }
    else if ( nullptr != pMsg )
    {
        OnCustomMsg( *pMsg );
    }
    else if ( nullptr != pCloud )
    {
        OnCloud( *pCloud );
    }
    else
    {
        QC_ERROR( "event without a CustomMsgDescriptor, PointCloudDescriptor or ImuDescriptor" );
        m_errorCount++;
    }
}

void SampleLidar::OnCustomMsg( CustomMsgDescriptor_t &msg )
{
    uint64_t frame = m_frames++;
    m_points += msg.pointNum;

    if ( msg.validSize != CustomMsgDescriptor_t::CalcBufferSize( msg.pointNum ) )
    {
        QC_ERROR( "frame %" PRIu64 " inconsistent: point_num %u validSize %zu", frame,
                  msg.pointNum, msg.validSize );
        m_errorCount++;
    }

    if ( 0U == ( frame % m_printEvery ) )
    {
        CustomPoint_t first{};
        if ( 0U < msg.pointNum )
        {
            std::memcpy( &first, msg.GetDataPtr(), sizeof( first ) );   // may be unaligned
        }
        printf( "%s frame %" PRIu64 ": %u points, ts %" PRIu64 " ns, timebase %" PRIu64
                " ns, frame_id %s, lidar_id %u, first (%.3f, %.3f, %.3f) offset_time %u\n",
                m_name.c_str(), frame, msg.pointNum, msg.timestampNs, msg.timebase,
                msg.frameId.CStr(), static_cast<unsigned>( msg.lidarId ), first.x, first.y,
                first.z, first.offsetTime );
    }

    PublishPoints( msg );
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

    PublishPoints( cloud );
}

void SampleLidar::PublishPoints( QCBufferDescriptorBase_t &desc )
{
    // The buffer is the sample's from here: hold it while the sample or any subscriber uses it
    // and return it to the node once the last one lets go, at the end of this callback without
    // lidar_topic. No copy of the points.
    std::shared_ptr<Pool_t> pool = m_pool;
    DescriptorRef_t hold( &desc,
                          [pool]( QCBufferDescriptorBase_t *p ) { ReturnPoints( *pool, *p ); } );
    if ( m_bLidarPub )
    {
        (void) m_lidarPub.Publish( hold );
    }
}

void SampleLidar::ReturnPoints( Pool_t &pool, QCBufferDescriptorBase_t &desc )
{
    std::lock_guard<std::mutex> lock( pool.mutex );
    if ( nullptr != pool.pNode )   // else deinitialized: the node took it back already
    {
        // Allowed from inside the callback, and from a subscriber thread.
        NodeFrameDescriptor frameDesc( QC_NODE_LIDAR_POINTS_BUFFER_ID + 1U );
        (void) frameDesc.SetBuffer( QC_NODE_LIDAR_POINTS_BUFFER_ID, desc );
        if ( QC_STATUS_OK != pool.pNode->ProcessFrameDescriptor( frameDesc ) )
        {
            pool.errors++;
        }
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

    if ( m_bImuPub )
    {
        // The node reuses the descriptor once it is back: publish a copy.
        DescriptorRef_t descriptor = std::make_shared<ImuDescriptor_t>( imu );
        (void) m_imuPub.Publish( descriptor );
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

    // Drop the descriptors still queued for the subscribers: the point clouds go back.
    m_lidarPub.Clear();
    m_imuPub.Clear();
    if ( QC_STATUS_OK == ret )
    {
        const uint32_t errors = m_errorCount.load() + m_pool->errors.load();
        LidarMonitor_t monitor{};
        uint32_t size = sizeof( monitor );
        if ( QC_STATUS_OK == m_node->GetMonitoringIfs().Place( &monitor, size ) )
        {
            printf( "%s: received %" PRIu64 " frames, %" PRIu64 " points, %" PRIu64
                    " IMU samples; %u sample errors\n",
                    m_name.c_str(), m_frames.load(), m_points.load(), m_imuSamples.load(),
                    errors );
            printf( "%s node: %" PRIu64 " packets, %" PRIu64 " frames published, %" PRIu64
                    " frames dropped, %" PRIu64 " points dropped; IMU %" PRIu64
                    " received, %" PRIu64 " published, %" PRIu64
                    " dropped; device state %u, %u config errors\n",
                    m_name.c_str(), monitor.packetsReceived, monitor.framesPublished,
                    monitor.framesDropped, monitor.pointsDropped, monitor.imuSamplesReceived,
                    monitor.imuSamplesPublished, monitor.imuSamplesDropped, monitor.deviceState,
                    monitor.deviceConfigErrors );
        }
        if ( 0U != errors )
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
    QCStatus_e ret;
    {
        // No return in flight, and none after: DeInitialize() takes back the buffers still
        // held. They live on in the pool until the last holder lets go.
        std::lock_guard<std::mutex> lock( m_pool->mutex );
        ret = m_node->DeInitialize();
        m_pool->pNode = nullptr;
    }
    m_node.reset();
    m_imus.clear();
    m_pool = std::make_shared<Pool_t>();
    return ret;
}

REGISTER_SAMPLE( Lidar, SampleLidar );

}   // namespace sample
}   // namespace QC
