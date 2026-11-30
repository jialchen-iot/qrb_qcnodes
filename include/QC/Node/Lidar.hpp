// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file Lidar.hpp
 * @brief A vendor-neutral 3D lidar source QCNode.
 *
 * Lidar receives point packets from a lidar driver (see
 * source/Library/LidarIface/ILidarDriver.hpp), assembles them into frames and
 * publishes every frame as a QRB::Memory::PointCloudDescriptor_t through the
 * event callback. The consumer hands the buffer back with
 * ProcessFrameDescriptor() once it is done with it.
 *
 * Compared with livox_ros_driver2 for ROS 2 (Jazzy; ROS 1 is not a target)
 * on /livox/lidar: pointFormat "livox_custom" has the point layout of
 * xfer_format 1 (livox_ros_driver2/msg/CustomMsg) and "livox" that of
 * xfer_format 0 (PointCloud2); frameIntervalMs 100 is the
 * same 10 Hz publish_freq and the livox driver applies "extrinsic_parameter"
 * the same way. Without any option the node gives what livox_ros_driver2
 * publishes when started with launch_ROS2/msg_MID360_launch.py:
 * pointFormat "livox_custom", frameId and imuFrameId "livox_frame", timestampSource
 * "auto" (LiDAR device time while PTP/gPTP/GPS synced, else CLOCK_REALTIME),
 * filterZeroPoints false, imuAccelInG true. The
 * node offers only the outputs of livox_ros_driver2.
 *
 * Samples of the built-in IMU (/livox/imu) are published one per event as a
 * QRB::Memory::ImuDescriptor_t at QC_NODE_LIDAR_IMU_BUFFER_ID, when
 * imuBufferIds lists output buffers for them; they are only counted
 * otherwise. An event carries either a point cloud or an IMU sample, the
 * buffer of the other id is not set. IMU buffers are handed back with
 * ProcessFrameDescriptor() too, at QC_NODE_LIDAR_IMU_BUFFER_ID; they carry
 * no data buffer and are matched by address, so hand back the descriptor
 * object the event carried, not a copy of it. The sample is
 * stamped like the point cloud (timestampSource); linear_acceleration is in g
 * like livox_ros_driver2 (m/s^2 with imuAccelInG false); orientation is not
 * estimated, (0, 0, 0, 1), and all covariances are 0, as livox_ros_driver2.
 *
 * Example static configuration:
 * @code
 * { "static": {
 *     "name": "lidar0", "id": 0,
 *     "driver": "livox",
 *     "driverConfig": { "sdkConfigPath": "/etc/livox/MID360_config.json",
 *                       "lidarIp": "192.168.1.12" },
 *     "frameMode": "time", "frameIntervalMs": 100,
 *     "pointFormat": "livox_custom", "frameId": "livox_frame", "timestampSource": "auto",
 *     "filterZeroPoints": false,
 *     "bufferIds": [ 0, 1, 2 ],
 *     "imuFrameId": "livox_frame", "imuAccelInG": true,
 *     "imuBufferIds": [ 3, 4, 5, 6 ] } }
 * @endcode
 *
 * Every QCNodeInit_t::buffers entry listed in bufferIds must be a
 * PointCloudDescriptor_t; its capacity is (size - offset) / pointStep points.
 * Every entry listed in imuBufferIds must be an ImuDescriptor_t; it holds one
 * sample (about 200 Hz on MID-360), so list enough of them to cover the time
 * the consumer holds one.
 */

#ifndef QRB_QC_NODE_LIDAR_HPP
#define QRB_QC_NODE_LIDAR_HPP

#include "QC/Node/NodeBase.hpp"
#include "QRB/Memory/Sensor/ImuDescriptor.hpp"
#include "QRB/Memory/Sensor/PointCloudDescriptor.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace QC
{
namespace Library
{
class ILidarDriver;
}   // namespace Library

namespace Node
{

/**
 * @brief The node type used to register the Lidar node with QCNodeFactory.
 *
 * QCNodeType_e has no lidar entry. CUSTOM_0 is taken by the Demo node; a
 * second registration of a type is ignored by the factory, so every node in
 * this repository needs its own CUSTOM_* slot.
 */
#define QC_NODE_TYPE_LIDAR QC_NODE_TYPE_CUSTOM_1

/** @brief Global buffer id of the PointCloudDescriptor_t in the published frame descriptor. */
#define QC_NODE_LIDAR_POINTS_BUFFER_ID 0U

/** @brief Global buffer id of the ImuDescriptor_t in the published frame descriptor. */
#define QC_NODE_LIDAR_IMU_BUFFER_ID 1U

/** @brief When a frame is closed. */
typedef enum
{
    QC_LIDAR_FRAME_MODE_TIME = 0, /**< every frameIntervalMs of sensor time */
    QC_LIDAR_FRAME_MODE_DRIVER,   /**< on the driver's frame end, frameIntervalMs as upper bound */
    QC_LIDAR_FRAME_MODE_MAX
} QCLidarFrameMode_e;

/**
 * @brief Layout of each point in the point cloud buffer, little endian.
 *
 * The fields are also described in PointCloudDescriptor_t::fields.
 *
 * QC_LIDAR_POINT_LIVOX is the packed livox_ros_driver2 PointCloud2 layout:
 * "tag" is the Livox point tag, "line" the laser line and "timestamp" the
 * absolute point time in ns (as float64), on the clock of
 * PointCloudDescriptor_t::timestampNs.
 *
 * QC_LIDAR_POINT_LIVOX_CUSTOM is the in-memory layout of
 * livox_ros_driver2::msg::CustomPoint (sizeof 20, one pad byte), so the
 * points can be copied into CustomMsg::points as they are: "offset_time" is
 * the point time in ns after CustomMsg::timebase, which is
 * PointCloudDescriptor_t::timestampNs, also header.stamp; point_num is width.
 * CustomMsg::lidar_id is not carried. "reflectivity" is the intensity clamped
 * to 0..255.
 */
typedef enum
{
    QC_LIDAR_POINT_LIVOX_CUSTOM = 0, /**< xfer_format 1, 20 B: offset_time uint32 @0, x, y, z
                                          float32 @4, reflectivity, tag, line uint8 @16, pad @19 */
    QC_LIDAR_POINT_LIVOX,            /**< xfer_format 0, 26 B: x, y, z, intensity float32,
                                          tag uint8 @16, line uint8 @17, timestamp float64 @18 */
    QC_LIDAR_POINT_MAX
} QCLidarPointFormat_e;

/** @brief Clock of PointCloudDescriptor_t::timestampNs. */
typedef enum
{
    QC_LIDAR_TIMESTAMP_HOST = 0, /**< CLOCK_REALTIME when the first packet of the frame arrived */
    QC_LIDAR_TIMESTAMP_SENSOR,   /**< sensor clock of the first point, PTP/gPTP when synced */
    QC_LIDAR_TIMESTAMP_AUTO,     /**< SENSOR while the sensor is synced, else HOST, as livox_ros_driver2 */
    QC_LIDAR_TIMESTAMP_MAX
} QCLidarTimestampSource_e;

/** @brief Device state reported in LidarMonitor_t::deviceState. */
typedef enum
{
    QC_LIDAR_DEVICE_UNKNOWN = 0,
    QC_LIDAR_DEVICE_CONNECTED,
    QC_LIDAR_DEVICE_STREAMING,
    QC_LIDAR_DEVICE_CONFIG_FAILED
} QCLidarDeviceState_e;

/** @brief Bytes per point of a point format, 0 if invalid. */
uint32_t QCLidarPointStep( QCLidarPointFormat_e format );

/** @brief The Lidar node configuration. */
typedef struct LidarConfig_s : public QCNodeConfigBase_t
{
    std::string driver;       /**< driver name given to the driver factory */
    std::string driverConfig; /**< "driverConfig" object as JSON, driver specific */
    QCLidarFrameMode_e frameMode = QC_LIDAR_FRAME_MODE_TIME;
    uint32_t frameIntervalMs = 100U;
    /** livox_custom, as livox_ros_driver2 msg_MID360_launch.py (xfer_format 1) */
    QCLidarPointFormat_e pointFormat = QC_LIDAR_POINT_LIVOX_CUSTOM;
    std::string frameId;      /**< PointCloudDescriptor_t::frameId */
    QCLidarTimestampSource_e timestampSource = QC_LIDAR_TIMESTAMP_AUTO; /**< as livox_ros_driver2 */
    bool bFilterZeroPoints = false; /**< drop (0, 0, 0) points; livox_ros_driver2 keeps them */
    std::vector<uint32_t> bufferIds;
    std::string imuFrameId;            /**< ImuDescriptor_t::frameId, default livox_frame */
    std::vector<uint32_t> imuBufferIds; /**< ImuDescriptor_t outputs, empty: IMU only counted */
    bool bImuAccelInG = true; /**< linear_acceleration in g as livox_ros_driver2, else m/s^2 */
} LidarConfig_t;

/** @brief The Lidar node monitoring data. */
typedef struct LidarMonitor_s : public QCNodeMonitoringBase_t
{
    uint64_t packetsReceived;    /**< packets accepted while running */
    uint64_t framesPublished;
    uint64_t framesDropped;      /**< frames lost because the consumer held every buffer */
    uint64_t pointsDropped;      /**< points lost because a frame overflowed its buffer */
    uint32_t deviceState;        /**< QCLidarDeviceState_e */
    uint32_t deviceConfigErrors; /**< DEVICE_CONFIG_FAILED events seen */
    uint64_t imuSamplesReceived;  /**< built-in IMU samples received while running */
    uint64_t imuSamplesPublished;
    uint64_t imuSamplesDropped;   /**< samples lost because the consumer held every IMU buffer */
} LidarMonitor_t;

class LidarImpl;

class LidarConfig final : public NodeConfigBase
{
public:
    explicit LidarConfig( Logger &logger );
    ~LidarConfig() = default;

    QCStatus_e VerifyAndSet( const std::string config, std::string &errors ) override;
    QCStatus_e GetOptions( std::string &options ) override;
    const QCNodeConfigBase_t &Get() override;

    const LidarConfig_t &GetLidarConfig() const { return m_config; }

private:
    QCStatus_e VerifyStaticConfig( DataTree &dt, std::string &errors );

    LidarConfig_t m_config;
    std::string m_options;
};

class LidarMonitoring final : public QCNodeMonitoringIfs
{
public:
    LidarMonitoring( Logger &logger, LidarImpl *&pImpl );
    ~LidarMonitoring() = default;

    QCStatus_e VerifyAndSet( const std::string config, std::string &errors ) override;
    QCStatus_e GetOptions( std::string &options ) override;
    /** @brief A snapshot taken at the time of the call. */
    const QCNodeMonitoringBase_t &Get() override;
    uint32_t GetMaximalSize() override;
    uint32_t GetCurrentSize() override;
    QCStatus_e Place( void *ptr, uint32_t &size ) override;

private:
    LidarMonitor_t m_data;
    Logger &m_logger;
    LidarImpl *&m_pImpl;
};

class Lidar final : public NodeBase
{
public:
    /** @brief Creates a driver by name; returns nullptr if it is unknown. */
    typedef std::function<std::unique_ptr<Library::ILidarDriver>( const std::string &driver )>
            DriverFactory_t;

    /** @brief Uses Library::CreateLidarDriver(). */
    Lidar();
    /** @brief Uses the given factory, e.g. to inject a fake driver in tests. */
    explicit Lidar( DriverFactory_t factory );
    ~Lidar();

    Lidar( const Lidar & ) = delete;
    Lidar &operator=( const Lidar & ) = delete;
    Lidar( Lidar && ) = delete;
    Lidar &operator=( Lidar && ) = delete;

    QCStatus_e Initialize( QCNodeInit_t &config ) override;
    QCNodeConfigIfs &GetConfigurationIfs() override;
    QCNodeMonitoringIfs &GetMonitoringIfs() override;
    QCStatus_e Start() override;
    /** @brief Hands a published PointCloudDescriptor_t back to the node. */
    QCStatus_e ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frameDesc ) override;
    QCStatus_e Stop() override;
    QCStatus_e DeInitialize() override;
    QCObjectState_e GetState() override;

private:
    LidarImpl *m_pImpl;
    LidarConfig m_configIfs;
    LidarMonitoring m_monitorIfs;
};

}   // namespace Node
}   // namespace QC

#endif   // QRB_QC_NODE_LIDAR_HPP
