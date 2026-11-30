// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file Lidar.hpp
 * @brief A vendor-neutral 3D lidar source QCNode.
 *
 * Lidar receives point packets from a lidar driver (see
 * source/Library/LidarIface/ILidarDriver.hpp), assembles them into frames and
 * publishes every frame through the event callback, as a
 * QRB::Memory::Vendor::Livox::CustomMsgDescriptor_t (pointFormat "livox_custom")
 * or a QRB::Memory::PointCloudDescriptor_t ("livox"). The consumer hands the
 * buffer back with ProcessFrameDescriptor() once it is done with it.
 *
 * Compared with livox_ros_driver2 for ROS 2 (Jazzy; ROS 1 is not a target)
 * on /livox/lidar: pointFormat "livox_custom" carries the data of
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
 * Buffers. The node follows the QCNode buffer model, as the RobotBase node:
 * - The application allocates every output buffer and passes it in
 *   QCNodeInit_t::buffers. outputBuffers tells, for each output, the indices
 *   of its buffers there. The node allocates no output buffer of its own.
 * - globalBufferIdMap tells where each output sits in a frame descriptor: in
 *   the frames the node reports, and in the ones the application passes to
 *   ProcessFrameDescriptor(). GetOptions() reports the map in use, as
 *   "bufferIdMap".
 *
 * | Name  | Slot | Descriptor (pointFormat)                            | livox_ros_driver2 |
 * | ----- | ---- | --------------------------------------------------- | ----------------- |
 * | lidar | 0    | Vendor::Livox::CustomMsgDescriptor_t (livox_custom) | /livox/lidar      |
 * |       |      | PointCloudDescriptor_t (livox)                      | /livox/lidar      |
 * | imu   | 1    | ImuDescriptor_t                                     | /livox/imu        |
 *
 * - lidar is required. Each of its buffers holds one frame; its capacity is
 *   (size - offset) / QCLidarPointStep( pointFormat ) points. The descriptor
 *   type must match pointFormat.
 * - imu is optional: without it the IMU samples are only counted. Each of its
 *   buffers holds one sample (about 200 Hz on MID-360), so give enough of them
 *   to cover the time the consumer holds one.
 * - The two outputs are not in step (10 Hz and 200 Hz) and may have different
 *   buffer counts. An event carries either a point cloud at the lidar slot or
 *   an IMU sample at the imu slot; the other slot is not set.
 * - The application hands each buffer back with ProcessFrameDescriptor(), at
 *   the slot of its output. IMU buffers carry no data buffer and are matched
 *   by address, so hand back the descriptor object the event carried, not a
 *   copy of it.
 * - Initialize() returns QC_STATUS_INVALID_BUF for a buffer of the wrong type.
 *
 * Threading. The driver threads only fill the buffers. Each closed frame and
 * each IMU sample is queued, and a thread of the node, started by Start(),
 * invokes the event callback, one event at a time in order, as
 * livox_ros_driver2 publishes from its own threads. A slow callback thus does
 * not hold up the vendor SDK: while it runs, the next frames fill the other
 * buffers; a frame is dropped (framesDropped) only once the consumer holds
 * every buffer. The queue holds at most one event per buffer.
 * - Give at least two lidar buffers: one is filled while the consumer holds
 *   the last frame.
 * - The callback may call ProcessFrameDescriptor(). Initialize(), Start(),
 *   Stop() and DeInitialize() return QC_STATUS_BAD_STATE from it.
 * - Stop() waits for the callback in progress and drops the events not yet
 *   delivered (framesDropped, imuSamplesDropped): no callback runs once it
 *   returns. Buffers held by the consumer may still be handed back after it.
 * - No ProcessFrameDescriptor() is in flight once Stop() or DeInitialize()
 *   returns. Initialize(), Start(), Stop() and DeInitialize() are serialized.
 *
 * The IMU sample is stamped like the point cloud (timestampSource);
 * linear_acceleration is in g like livox_ros_driver2 (m/s^2 with imuAccelInG
 * false); orientation is not estimated, (0, 0, 0, 1), and all covariances are
 * 0, as livox_ros_driver2.
 *
 * Example static configuration:
 * @code
 * { "static": {
 *     "name": "lidar0", "id": 0, "logLevel": "ERROR",
 *     "driver": "livox",
 *     "driverConfig": { "sdkConfigPath": "/etc/livox/MID360_config.json",
 *                       "lidarIp": "192.168.1.12" },
 *     "frameMode": "time", "frameIntervalMs": 100,
 *     "pointFormat": "livox_custom", "frameId": "livox_frame", "timestampSource": "auto",
 *     "filterZeroPoints": false,
 *     "imuFrameId": "livox_frame", "imuAccelInG": true,
 *     "outputBuffers": [
 *         { "name": "lidar", "bufferIds": [ 0, 1, 2 ] },
 *         { "name": "imu", "bufferIds": [ 3, 4, 5, 6 ] } ],
 *     "globalBufferIdMap": [
 *         { "name": "lidar", "id": 0 },
 *         { "name": "imu", "id": 1 } ] } }
 * @endcode
 */

#ifndef QRB_QC_NODE_LIDAR_HPP
#define QRB_QC_NODE_LIDAR_HPP

#include "QC/Node/NodeBase.hpp"
#include "QRB/Memory/Sensor/ImuDescriptor.hpp"
#include "QRB/Memory/Sensor/PointCloudDescriptor.hpp"
#include "QRB/Memory/Vendor/Livox/CustomMsgDescriptor.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <shared_mutex>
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
 * QCNodeType_e has no lidar entry. CUSTOM_0 is the Demo node, CUSTOM_1 the
 * RealSense node, CUSTOM_2 and CUSTOM_3 the HCM stream probe and IPC adapter
 * nodes of qrb_ros_adapter, CUSTOM_4 the IMU node and CUSTOM_5 the RobotBase
 * node. A second registration of a type is ignored by the factory, so every
 * node needs its own CUSTOM_* slot. CUSTOM_6 needs the QcNode patch that
 * extends QCNodeType_e beyond CUSTOM_4.
 */
#define QC_NODE_TYPE_LIDAR QC_NODE_TYPE_CUSTOM_6

/** @brief The QCNode Lidar version, "version" of GetOptions(). */
#define QCNODE_LIDAR_VERSION_MAJOR 1U
#define QCNODE_LIDAR_VERSION_MINOR 0U
#define QCNODE_LIDAR_VERSION_PATCH 0U
#define QCNODE_LIDAR_VERSION                                                                       \
    ( ( QCNODE_LIDAR_VERSION_MAJOR << 16U ) | ( QCNODE_LIDAR_VERSION_MINOR << 8U ) |               \
      QCNODE_LIDAR_VERSION_PATCH )

/** @brief Default frame descriptor slot of the lidar output (the point cloud). */
#define QC_NODE_LIDAR_POINTS_BUFFER_ID 0U

/** @brief Default frame descriptor slot of the imu output, ImuDescriptor_t. */
#define QC_NODE_LIDAR_IMU_BUFFER_ID 1U

/** @brief The largest globalBufferIdMap id. */
#define QC_NODE_LIDAR_MAX_GLOBAL_BUFFER_ID 255U

/** @brief When a frame is closed. */
typedef enum
{
    QC_LIDAR_FRAME_MODE_TIME = 0, /**< every frameIntervalMs of sensor time */
    QC_LIDAR_FRAME_MODE_DRIVER,   /**< on the driver's frame end, frameIntervalMs as upper bound */
    QC_LIDAR_FRAME_MODE_MAX
} QCLidarFrameMode_e;

/**
 * @brief Output descriptor and point layout of the lidar output, little endian.
 *
 * QC_LIDAR_POINT_LIVOX_CUSTOM: QRB::Memory::Vendor::Livox::CustomMsgDescriptor_t,
 * the data of livox_ros_driver2::msg::CustomMsg. The buffer holds pointNum
 * CustomPoint_t (sizeof 20, one pad byte): offsetTime is the point time in ns
 * after timebase; timebase and timestampNs (header.stamp) are the time of the
 * first point; lidarId 0; reflectivity is the intensity clamped to 0..255.
 *
 * QC_LIDAR_POINT_LIVOX: QRB::Memory::PointCloudDescriptor_t, the packed
 * livox_ros_driver2 PointCloud2 layout, also described in its fields: "tag" is
 * the Livox point tag, "line" the laser line and "timestamp" the absolute point
 * time in ns (as float64), on the clock of timestampNs.
 */
typedef enum
{
    QC_LIDAR_POINT_LIVOX_CUSTOM = 0, /**< xfer_format 1, 20 B: offset_time uint32 @0, x, y, z
                                          float32 @4, reflectivity, tag, line uint8 @16, pad @19 */
    QC_LIDAR_POINT_LIVOX,            /**< xfer_format 0, 26 B: x, y, z, intensity float32,
                                          tag uint8 @16, line uint8 @17, timestamp float64 @18 */
    QC_LIDAR_POINT_MAX
} QCLidarPointFormat_e;

/** @brief Clock of the timestampNs of the point cloud and of the IMU sample. */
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
    Logger_Level_e logLevel = LOGGER_LEVEL_ERROR; /**< "logLevel" */
    std::string driver;       /**< driver name given to the driver factory */
    std::string driverConfig; /**< "driverConfig" object as JSON, driver specific */
    QCLidarFrameMode_e frameMode = QC_LIDAR_FRAME_MODE_TIME;
    uint32_t frameIntervalMs = 100U;
    /** livox_custom, as livox_ros_driver2 msg_MID360_launch.py (xfer_format 1) */
    QCLidarPointFormat_e pointFormat = QC_LIDAR_POINT_LIVOX_CUSTOM;
    std::string frameId;      /**< frameId of the point cloud descriptor */
    QCLidarTimestampSource_e timestampSource = QC_LIDAR_TIMESTAMP_AUTO; /**< as livox_ros_driver2 */
    bool bFilterZeroPoints = false; /**< drop (0, 0, 0) points; livox_ros_driver2 keeps them */
    std::vector<uint32_t> bufferIds;    /**< outputBuffers lidar, type as pointFormat */
    std::string imuFrameId;             /**< ImuDescriptor_t::frameId, default livox_frame */
    std::vector<uint32_t> imuBufferIds; /**< outputBuffers imu: ImuDescriptor_t, may be empty */
    bool bImuAccelInG = true; /**< linear_acceleration in g as livox_ros_driver2, else m/s^2 */
    /** globalBufferIdMap lidar: frame descriptor slot of the point cloud */
    uint32_t pointsGlobalBufferId = QC_NODE_LIDAR_POINTS_BUFFER_ID;
    /** globalBufferIdMap imu: frame descriptor slot of the IMU sample */
    uint32_t imuGlobalBufferId = QC_NODE_LIDAR_IMU_BUFFER_ID;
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
    uint32_t eventsQueued;        /**< events waiting for the callback or in it */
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
    QCStatus_e ParseOutputBuffers( DataTree &dt, LidarConfig_t &cfg, std::string &errors );
    QCStatus_e ParseGlobalBufferIdMap( DataTree &dt, LidarConfig_t &cfg, std::string &errors );

    LidarConfig_t m_config;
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
    /** @brief Hands a published buffer back to the node, at the slot of its output. */
    QCStatus_e ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frameDesc ) override;
    QCStatus_e Stop() override;
    QCStatus_e DeInitialize() override;
    QCObjectState_e GetState() override;

private:
    QCStatus_e InitializeLocked( QCNodeInit_t &config );

private:
    LidarImpl *m_pImpl;
    LidarConfig m_configIfs;
    LidarMonitoring m_monitorIfs;
    /** Serializes Initialize(), Start(), Stop() and DeInitialize(). */
    std::mutex m_lifecycleMutex;
    /** Held shared by ProcessFrameDescriptor(), exclusive by Stop() and DeInitialize(): no call is
     * in flight once they return. */
    std::shared_mutex m_processMutex;
};

}   // namespace Node
}   // namespace QC

#endif   // QRB_QC_NODE_LIDAR_HPP
