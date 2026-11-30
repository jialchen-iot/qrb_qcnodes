// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file ILidarDriver.hpp
 * @brief Vendor-neutral lidar driver interface used by the Lidar QCNode.
 *
 * A driver turns one vendor SDK into a stream of LidarPacket_t. Everything
 * vendor specific -- SDK configuration files, device addressing, device
 * configuration commands, the raw point formats -- stays behind this
 * interface; the node only assembles packets into point cloud frames.
 *
 * This header does not include any vendor SDK header, so the node and its unit
 * tests build against it alone and the tests can inject a fake driver.
 */

#ifndef QRB_QC_LIBRARY_ILIDAR_DRIVER_HPP
#define QRB_QC_LIBRARY_ILIDAR_DRIVER_HPP

#include "QC/Common/QCDefs.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace QC
{
namespace Library
{

/**
 * @brief One point, already converted to metres.
 *
 * The coordinates are in the frame the driver was configured for: drivers that
 * support extrinsic parameters (e.g. livox "lidar_configs") apply them before
 * the point is delivered, so the node never transforms points itself.
 */
typedef struct LidarPoint
{
    float x;
    float y;
    float z;
    float intensity;   /**< vendor reflectivity/intensity, unscaled */
    uint16_t ring;     /**< laser/line index, 0 if the sensor has no rings */
    uint8_t tag;       /**< vendor point tag (Livox: return/noise flags), 0 if none */
    uint32_t offsetNs; /**< time of this point after LidarPacket_t::timestampNs */
} LidarPoint_t;

/**
 * @brief One sample of the IMU built into the lidar (e.g. Livox MID-360, HAP).
 *
 * Units are the ones the sensor reports, the same as livox_ros_driver2
 * publishes on /livox/imu: angular velocity in rad/s, linear acceleration in
 * g (multiply by 9.80665 for m/s^2).
 */
typedef struct LidarImuSample
{
    uint64_t timestampNs; /**< sensor time of the sample, in ns, same clock as LidarPacket_t */
    bool bTimeSynced;     /**< sensor clock is synced (PTP/gPTP/GPS) */
    float gyroX;          /**< rad/s */
    float gyroY;
    float gyroZ;
    float accX; /**< g */
    float accY;
    float accZ;
} LidarImuSample_t;

/** @brief A batch of points delivered by the driver, typically one UDP packet. */
typedef struct LidarPacket
{
    uint64_t timestampNs;        /**< sensor time of the first point, in ns */
    bool bTimeSynced;            /**< sensor clock is synced (PTP/gPTP/GPS) */
    bool bFrameEnd;              /**< last packet of a sensor frame, see HasFrameBoundary() */
    uint32_t numPoints;
    const LidarPoint_t *pPoints; /**< valid only for the duration of the callback */
} LidarPacket_t;

/** @brief Device state changes reported through the event callback. */
typedef enum
{
    LIDAR_DRIVER_EVENT_DEVICE_CONNECTED = 1,   /**< the device was discovered */
    LIDAR_DRIVER_EVENT_DEVICE_STREAMING = 2,   /**< device configured, point data expected */
    LIDAR_DRIVER_EVENT_DEVICE_CONFIG_FAILED = 3 /**< a device configuration command failed */
} LidarDriverEvent_e;

class ILidarDriver
{
public:
    typedef std::function<void( const LidarPacket_t &packet )> PacketCallback_t;
    typedef std::function<void( LidarDriverEvent_e event, const char *detail )> EventCallback_t;
    typedef std::function<void( const LidarImuSample_t &sample )> ImuCallback_t;

    virtual ~ILidarDriver() = default;

    /**
     * @brief Parse the driver configuration and bring up the vendor SDK.
     * @param driverConfigJson the "driverConfig" object of the node static
     *        configuration, as a JSON string. Its schema is driver specific.
     * @param errors receives a human readable reason on failure.
     */
    virtual QCStatus_e Init( const std::string &driverConfigJson, std::string &errors ) = 0;

    /**
     * @brief Callbacks run on a driver thread. Set them before Init(); passing
     *        nullptr after Uninit() is always safe.
     */
    virtual void SetPacketCallback( PacketCallback_t callback ) = 0;
    virtual void SetEventCallback( EventCallback_t callback ) = 0;
    /** @brief Samples of the built-in IMU; never called by a driver without one. */
    virtual void SetImuCallback( ImuCallback_t callback ) = 0;

    /**
     * @brief Whether the driver marks LidarPacket_t::bFrameEnd. Only then may
     *        the node be configured with frameMode "driver".
     */
    virtual bool HasFrameBoundary() const = 0;

    virtual QCStatus_e Start() = 0;
    virtual QCStatus_e Stop() = 0;

    /** @brief Shut the SDK down; no callback runs once this returns. */
    virtual void Uninit() = 0;
};

/**
 * @brief Create a driver by name, e.g. "livox".
 * @return nullptr if the name is unknown or the driver was not built because
 *         its vendor SDK was not found at configure time.
 */
std::unique_ptr<ILidarDriver> CreateLidarDriver( const std::string &driver );

}   // namespace Library
}   // namespace QC

#endif   // QRB_QC_LIBRARY_ILIDAR_DRIVER_HPP
