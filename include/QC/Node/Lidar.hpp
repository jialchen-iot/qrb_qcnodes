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
 * Example static configuration:
 * @code
 * { "static": {
 *     "name": "lidar0", "id": 0,
 *     "driver": "livox",
 *     "driverConfig": { "sdkConfigPath": "/etc/livox/MID360_config.json",
 *                       "lidarIp": "192.168.1.12" },
 *     "frameMode": "time", "frameIntervalMs": 100,
 *     "pointFormat": "xyzi", "frameId": "lidar", "timestampSource": "host",
 *     "filterZeroPoints": true,
 *     "bufferIds": [ 0, 1, 2 ] } }
 * @endcode
 *
 * Every QCNodeInit_t::buffers entry listed in bufferIds must be a
 * PointCloudDescriptor_t; its capacity is (size - offset) / pointStep points.
 */

#ifndef QRB_QC_NODE_LIDAR_HPP
#define QRB_QC_NODE_LIDAR_HPP

#include "QC/Node/NodeBase.hpp"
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
 * The fields are also described in PointCloudDescriptor_t::fields. "time" is
 * the point time in seconds after the first point of the frame.
 */
typedef enum
{
    QC_LIDAR_POINT_XYZI = 0, /**< 16 B: x, y, z, intensity float32; same bytes as float32 [N, 4] */
    QC_LIDAR_POINT_XYZIT,    /**< 20 B: x, y, z, intensity, time float32 */
    QC_LIDAR_POINT_XYZIRT,   /**< 24 B: x, y, z, intensity float32, ring uint16 @16, time float32 @20 */
    QC_LIDAR_POINT_MAX
} QCLidarPointFormat_e;

/** @brief Clock of PointCloudDescriptor_t::timestampNs. */
typedef enum
{
    QC_LIDAR_TIMESTAMP_HOST = 0, /**< CLOCK_MONOTONIC when the first packet of the frame arrived */
    QC_LIDAR_TIMESTAMP_SENSOR,   /**< sensor clock of the first point, PTP/gPTP when synced */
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
    QCLidarPointFormat_e pointFormat = QC_LIDAR_POINT_XYZI;
    std::string frameId;      /**< PointCloudDescriptor_t::frameId */
    QCLidarTimestampSource_e timestampSource = QC_LIDAR_TIMESTAMP_HOST;
    bool bFilterZeroPoints = true; /**< drop (0, 0, 0) points, how Livox reports no return */
    std::vector<uint32_t> bufferIds;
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
