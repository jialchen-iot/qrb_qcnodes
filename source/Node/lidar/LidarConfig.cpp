// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "QC/Node/Lidar.hpp"

namespace QC
{
namespace Node
{

namespace
{

constexpr uint32_t LIDAR_DEFAULT_FRAME_INTERVAL_MS = 100U;   // 10 Hz, as livox_ros_driver2
constexpr uint32_t LIDAR_MIN_FRAME_INTERVAL_MS = 10U;
constexpr uint32_t LIDAR_MAX_FRAME_INTERVAL_MS = 1000U;
// Defaults reproduce livox_ros_driver2 1.2.8 (ROS 2) with its launch files.
constexpr const char *LIDAR_DEFAULT_POINT_FORMAT = "livox_custom"; // xfer_format 1 (msg_MID360_launch)
constexpr const char *LIDAR_DEFAULT_FRAME_ID = "livox_frame";     // frame_id of the launch files
constexpr const char *LIDAR_DEFAULT_IMU_FRAME_ID = "livox_frame"; // hard-coded for /livox/imu
constexpr const char *LIDAR_DEFAULT_TIMESTAMP_SOURCE = "auto";    // device time if synced, else host
constexpr bool LIDAR_DEFAULT_FILTER_ZERO_POINTS = false;          // (0, 0, 0) points are kept
constexpr bool LIDAR_DEFAULT_IMU_ACCEL_IN_G = true;               // acceleration copied in g

QCLidarFrameMode_e ParseFrameMode( const std::string &mode )
{
    QCLidarFrameMode_e ret = QC_LIDAR_FRAME_MODE_MAX;
    if ( "time" == mode )
    {
        ret = QC_LIDAR_FRAME_MODE_TIME;
    }
    else if ( "driver" == mode )
    {
        ret = QC_LIDAR_FRAME_MODE_DRIVER;
    }
    return ret;
}

QCLidarPointFormat_e ParsePointFormat( const std::string &format )
{
    QCLidarPointFormat_e ret = QC_LIDAR_POINT_MAX;
    if ( "livox" == format )
    {
        ret = QC_LIDAR_POINT_LIVOX;
    }
    else if ( "livox_custom" == format )
    {
        ret = QC_LIDAR_POINT_LIVOX_CUSTOM;
    }
    return ret;
}

QCLidarTimestampSource_e ParseTimestampSource( const std::string &source )
{
    QCLidarTimestampSource_e ret = QC_LIDAR_TIMESTAMP_MAX;
    if ( "host" == source )
    {
        ret = QC_LIDAR_TIMESTAMP_HOST;
    }
    else if ( "sensor" == source )
    {
        ret = QC_LIDAR_TIMESTAMP_SENSOR;
    }
    else if ( "auto" == source )
    {
        ret = QC_LIDAR_TIMESTAMP_AUTO;
    }
    return ret;
}

}   // namespace

LidarConfig::LidarConfig( Logger &logger ) : NodeConfigBase( logger ) {}

QCStatus_e LidarConfig::VerifyStaticConfig( DataTree &dt, std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;
    LidarConfig_t cfg;

    cfg.nodeId.name = dt.Get<std::string>( "name", "" );
    if ( cfg.nodeId.name.empty() )
    {
        errors += "the name is empty, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    uint32_t id = dt.Get<uint32_t>( "id", UINT32_MAX );
    if ( UINT8_MAX < id )
    {
        errors += "the id is missing or larger than 255, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }
    cfg.nodeId.id = static_cast<uint8_t>( id );
    cfg.nodeId.type = QC_NODE_TYPE_LIDAR;

    cfg.driver = dt.Get<std::string>( "driver", "" );
    if ( cfg.driver.empty() )
    {
        errors += "the driver is empty, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    // Opaque to the node, validated by the driver at Initialize().
    cfg.driverConfig = "{}";
    if ( dt.Exists( "driverConfig" ) )
    {
        DataTree driverDt;
        if ( QC_STATUS_OK == dt.Get( "driverConfig", driverDt ) )
        {
            cfg.driverConfig = driverDt.Dump();
        }
        else
        {
            errors += "the driverConfig is not an object, ";
            status = QC_STATUS_BAD_ARGUMENTS;
        }
    }

    cfg.frameMode = ParseFrameMode( dt.Get<std::string>( "frameMode", "time" ) );
    if ( QC_LIDAR_FRAME_MODE_MAX == cfg.frameMode )
    {
        errors += "the frameMode is not time or driver, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    cfg.frameIntervalMs = dt.Get<uint32_t>( "frameIntervalMs", LIDAR_DEFAULT_FRAME_INTERVAL_MS );
    if ( ( LIDAR_MIN_FRAME_INTERVAL_MS > cfg.frameIntervalMs ) ||
         ( LIDAR_MAX_FRAME_INTERVAL_MS < cfg.frameIntervalMs ) )
    {
        errors += "the frameIntervalMs is out of [10, 1000], ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    cfg.pointFormat = ParsePointFormat( dt.Get<std::string>( "pointFormat", LIDAR_DEFAULT_POINT_FORMAT ) );
    if ( QC_LIDAR_POINT_MAX == cfg.pointFormat )
    {
        errors += "the pointFormat is not livox_custom or livox, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    cfg.frameId = dt.Get<std::string>( "frameId", LIDAR_DEFAULT_FRAME_ID );
    if ( cfg.frameId.empty() || ( cfg.frameId.size() > QRB::Memory::QRB_FRAME_ID_MAX_LEN ) )
    {
        errors += "the frameId is empty or longer than " +
                  std::to_string( QRB::Memory::QRB_FRAME_ID_MAX_LEN ) + ", ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    cfg.timestampSource = ParseTimestampSource( dt.Get<std::string>( "timestampSource", LIDAR_DEFAULT_TIMESTAMP_SOURCE ) );
    if ( QC_LIDAR_TIMESTAMP_MAX == cfg.timestampSource )
    {
        errors += "the timestampSource is not host, sensor or auto, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    cfg.bFilterZeroPoints = dt.Get<bool>( "filterZeroPoints", LIDAR_DEFAULT_FILTER_ZERO_POINTS );

    cfg.bufferIds = dt.Get<uint32_t>( "bufferIds", std::vector<uint32_t>{} );
    if ( cfg.bufferIds.empty() )
    {
        errors += "the bufferIds is empty, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    // livox_ros_driver2 stamps /livox/imu with "livox_frame", whatever frame_id is.
    cfg.imuFrameId = dt.Get<std::string>( "imuFrameId", LIDAR_DEFAULT_IMU_FRAME_ID );
    if ( cfg.imuFrameId.empty() || ( cfg.imuFrameId.size() > QRB::Memory::QRB_FRAME_ID_MAX_LEN ) )
    {
        errors += "the imuFrameId is empty or longer than " +
                  std::to_string( QRB::Memory::QRB_FRAME_ID_MAX_LEN ) + ", ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    cfg.imuBufferIds = dt.Get<uint32_t>( "imuBufferIds", std::vector<uint32_t>{} );
    cfg.bImuAccelInG = dt.Get<bool>( "imuAccelInG", LIDAR_DEFAULT_IMU_ACCEL_IN_G );

    if ( QC_STATUS_OK == status )
    {
        m_config = cfg;
    }

    return status;
}

QCStatus_e LidarConfig::VerifyAndSet( const std::string config, std::string &errors )
{
    QCStatus_e status = NodeConfigBase::VerifyAndSet( config, errors );
    if ( QC_STATUS_OK == status )
    {
        DataTree dt;
        status = m_dataTree.Get( "static", dt );
        if ( QC_STATUS_OK == status )
        {
            status = VerifyStaticConfig( dt, errors );
        }
        else
        {
            errors += "no static section, ";
        }
    }
    return status;
}

QCStatus_e LidarConfig::GetOptions( std::string &options )
{
    if ( m_options.empty() )
    {
        DataTree dt;
        dt.Set<std::string>( "description", "Lidar node configuration options" );
        dt.Set<std::string>( "name", "Node name" );
        dt.Set<std::string>( "id", "Node id, 0..255" );
        dt.Set<std::string>( "driver", "Lidar driver name, e.g. livox" );
        dt.Set<std::string>( "driverConfig", "Driver specific object" );
        dt.Set<std::string>( "frameMode", "time | driver, default time" );
        dt.Set<std::string>( "frameIntervalMs", "Frame length in ms, 10..1000, default 100" );
        dt.Set<std::string>( "pointFormat", "livox_custom (xfer_format 1, CustomMsg) | livox (xfer_format 0, PointCloud2), default livox_custom" );
        dt.Set<std::string>( "frameId", "Coordinate frame id, default livox_frame" );
        dt.Set<std::string>( "timestampSource", "auto | sensor | host, default auto (as livox_ros_driver2)" );
        dt.Set<std::string>( "filterZeroPoints", "Drop (0, 0, 0) points, default false (kept as livox_ros_driver2)" );
        dt.Set<std::string>( "bufferIds", "Indices of the output PointCloudDescriptor buffers" );
        dt.Set<std::string>( "imuFrameId", "Coordinate frame id of the IMU, default livox_frame" );
        dt.Set<std::string>( "imuBufferIds",
                             "Indices of the output ImuDescriptor buffers, default none "
                             "(IMU samples only counted)" );
        dt.Set<std::string>( "imuAccelInG",
                             "linear_acceleration in g as livox_ros_driver2, default true "
                             "(false: m/s^2)" );
        m_options = dt.Dump();
    }
    options = m_options;
    return QC_STATUS_OK;
}

const QCNodeConfigBase_t &LidarConfig::Get()
{
    return m_config;
}

}   // namespace Node
}   // namespace QC
