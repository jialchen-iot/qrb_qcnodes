// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "QC/Node/Lidar.hpp"

#include <set>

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
// outputBuffers and globalBufferIdMap names, the livox_ros_driver2 topics /livox/lidar, /livox/imu.
constexpr const char *LIDAR_OUTPUT_POINTS = "lidar";
constexpr const char *LIDAR_OUTPUT_IMU = "imu";

Logger_Level_e ParseLogLevel( const std::string &level, bool &bValid )
{
    bValid = true;
    Logger_Level_e result = LOGGER_LEVEL_ERROR;
    if ( "VERBOSE" == level )
    {
        result = LOGGER_LEVEL_VERBOSE;
    }
    else if ( "DEBUG" == level )
    {
        result = LOGGER_LEVEL_DEBUG;
    }
    else if ( "INFO" == level )
    {
        result = LOGGER_LEVEL_INFO;
    }
    else if ( "WARN" == level )
    {
        result = LOGGER_LEVEL_WARN;
    }
    else if ( "ERROR" != level )
    {
        bValid = false;
    }
    return result;
}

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

    bool bValid = true;
    cfg.logLevel = ParseLogLevel( dt.Get<std::string>( "logLevel", "ERROR" ), bValid );
    if ( !bValid )
    {
        errors += "the logLevel is not VERBOSE, DEBUG, INFO, WARN or ERROR, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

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

    if ( QC_STATUS_OK != ParseOutputBuffers( dt, cfg, errors ) )
    {
        status = QC_STATUS_BAD_ARGUMENTS;
    }
    if ( QC_STATUS_OK != ParseGlobalBufferIdMap( dt, cfg, errors ) )
    {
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

    cfg.bImuAccelInG = dt.Get<bool>( "imuAccelInG", LIDAR_DEFAULT_IMU_ACCEL_IN_G );

    if ( QC_STATUS_OK == status )
    {
        m_config = cfg;
    }

    return status;
}

QCStatus_e LidarConfig::ParseOutputBuffers( DataTree &dt, LidarConfig_t &cfg, std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;
    std::vector<DataTree> outputBuffers;

    // outputBuffers: the buffers of each output, by index in QCNodeInit_t::buffers.
    if ( QC_STATUS_OK != dt.Get( "outputBuffers", outputBuffers ) )
    {
        errors += "no outputBuffers, or it is not an array, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    std::set<std::string> names;
    std::set<uint32_t> used;
    for ( DataTree &entry : outputBuffers )
    {
        std::string name = entry.Get<std::string>( "name", "" );
        std::vector<uint32_t> bufferIds =
                entry.Get<uint32_t>( "bufferIds", std::vector<uint32_t>{} );
        if ( name.empty() || bufferIds.empty() )
        {
            errors += "an outputBuffers entry needs a name and bufferIds, ";
            status = QC_STATUS_BAD_ARGUMENTS;
            continue;
        }
        if ( !names.insert( name ).second )
        {
            errors += "outputBuffers lists " + name + " twice, ";
            status = QC_STATUS_BAD_ARGUMENTS;
        }
        for ( uint32_t bufferId : bufferIds )
        {
            if ( !used.insert( bufferId ).second )
            {
                errors += "the buffer " + std::to_string( bufferId ) +
                          " of QCNodeInit_t::buffers is given twice, ";
                status = QC_STATUS_BAD_ARGUMENTS;
            }
        }
        if ( LIDAR_OUTPUT_POINTS == name )
        {
            cfg.bufferIds = bufferIds;
        }
        else if ( LIDAR_OUTPUT_IMU == name )
        {
            cfg.imuBufferIds = bufferIds;
        }
        else
        {
            errors += "outputBuffers names " + name + ", not an output (lidar, imu), ";
            status = QC_STATUS_BAD_ARGUMENTS;
        }
    }

    if ( ( QC_STATUS_OK == status ) && cfg.bufferIds.empty() )
    {
        errors += "outputBuffers has no lidar entry, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    return status;
}

QCStatus_e LidarConfig::ParseGlobalBufferIdMap( DataTree &dt, LidarConfig_t &cfg,
                                                std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;
    std::vector<DataTree> globalBufferIdMap;

    // globalBufferIdMap: the frame descriptor slot of each output, defaults lidar 0 and imu 1.
    cfg.pointsGlobalBufferId = QC_NODE_LIDAR_POINTS_BUFFER_ID;
    cfg.imuGlobalBufferId = QC_NODE_LIDAR_IMU_BUFFER_ID;
    QCStatus_e status2 = dt.Get( "globalBufferIdMap", globalBufferIdMap );
    if ( QC_STATUS_OUT_OF_BOUND == status2 )
    {
        /* OK if not configured, the defaults apply */
    }
    else if ( QC_STATUS_OK != status2 )
    {
        errors += "the globalBufferIdMap is invalid, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }
    else
    {
        std::set<std::string> names;
        for ( DataTree &entry : globalBufferIdMap )
        {
            std::string name = entry.Get<std::string>( "name", "" );
            uint32_t slot = entry.Get<uint32_t>( "id", UINT32_MAX );
            if ( name.empty() || ( UINT32_MAX == slot ) )
            {
                errors += "a globalBufferIdMap entry needs a name and an id, ";
                status = QC_STATUS_BAD_ARGUMENTS;
                continue;
            }
            if ( !names.insert( name ).second )
            {
                errors += "globalBufferIdMap lists " + name + " twice, ";
                status = QC_STATUS_BAD_ARGUMENTS;
            }
            if ( QC_NODE_LIDAR_MAX_GLOBAL_BUFFER_ID < slot )
            {
                errors += "the globalBufferIdMap id of " + name + " is larger than " +
                          std::to_string( QC_NODE_LIDAR_MAX_GLOBAL_BUFFER_ID ) + ", ";
                status = QC_STATUS_BAD_ARGUMENTS;
            }
            if ( LIDAR_OUTPUT_POINTS == name )
            {
                cfg.pointsGlobalBufferId = slot;
            }
            else if ( LIDAR_OUTPUT_IMU == name )
            {
                cfg.imuGlobalBufferId = slot;
            }
            else
            {
                errors += "unknown globalBufferIdMap name " + name + " (lidar, imu), ";
                status = QC_STATUS_BAD_ARGUMENTS;
            }
        }
    }

    if ( ( QC_STATUS_OK == status ) && ( cfg.pointsGlobalBufferId == cfg.imuGlobalBufferId ) )
    {
        errors += "lidar and imu have the same globalBufferIdMap id " +
                  std::to_string( cfg.imuGlobalBufferId ) + ", ";
        status = QC_STATUS_BAD_ARGUMENTS;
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
    DataTree dt;
    dt.Set<std::string>( "description", "Lidar node configuration options" );
    dt.Set<uint32_t>( "version", QCNODE_LIDAR_VERSION );
    dt.Set<std::string>( "name", "Node name" );
    dt.Set<std::string>( "id", "Node id, 0..255" );
    dt.Set<std::string>( "logLevel", "VERBOSE | DEBUG | INFO | WARN | ERROR, default ERROR" );
    dt.Set<std::string>( "driver", "Lidar driver name, e.g. livox" );
    dt.Set<std::string>( "driverConfig", "Driver specific object" );
    dt.Set<std::string>( "frameMode", "time | driver, default time" );
    dt.Set<std::string>( "frameIntervalMs", "Frame length in ms, 10..1000, default 100" );
    dt.Set<std::string>( "pointFormat", "livox_custom (xfer_format 1, CustomMsg) | livox (xfer_format 0, PointCloud2), default livox_custom" );
    dt.Set<std::string>( "frameId", "Coordinate frame id, default livox_frame" );
    dt.Set<std::string>( "timestampSource", "auto | sensor | host, default auto (as livox_ros_driver2)" );
    dt.Set<std::string>( "filterZeroPoints", "Drop (0, 0, 0) points, default false (kept as livox_ros_driver2)" );
    dt.Set<std::string>( "imuFrameId", "Coordinate frame id of the IMU, default livox_frame" );
    dt.Set<std::string>( "imuAccelInG",
                         "linear_acceleration in g as livox_ros_driver2, default true "
                         "(false: m/s^2)" );
    dt.Set<std::string>( "outputBuffers",
                         "[ { name, bufferIds } ]: the indices in QCNodeInit_t::buffers of "
                         "each output; lidar (required; CustomMsgDescriptor for livox_custom, "
                         "PointCloudDescriptor for livox), imu "
                         "(ImuDescriptor, optional, without it the IMU samples are only "
                         "counted)" );
    dt.Set<std::string>( "globalBufferIdMap",
                         "[ { name, id } ]: the frame descriptor slot of each output, "
                         "default lidar 0, imu 1" );

    // The slots in use, so that a consumer node knows where to find each output.
    std::vector<DataTree> idMap( 2 );
    idMap[0].Set<std::string>( "name", LIDAR_OUTPUT_POINTS );
    idMap[0].Set<uint32_t>( "id", m_config.pointsGlobalBufferId );
    idMap[1].Set<std::string>( "name", LIDAR_OUTPUT_IMU );
    idMap[1].Set<uint32_t>( "id", m_config.imuGlobalBufferId );
    dt.Set( "bufferIdMap", idMap );
    options = dt.Dump();
    return QC_STATUS_OK;
}

const QCNodeConfigBase_t &LidarConfig::Get()
{
    return m_config;
}

}   // namespace Node
}   // namespace QC
