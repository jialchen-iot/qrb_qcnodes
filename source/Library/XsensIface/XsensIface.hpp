// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file XsensIface.hpp
 * @brief The interface to an Xsens MTi inertial sensor, which the IMU QCNode reads its samples
 * through.
 *
 * XsensDevice hides the Xsens Device API (XDA, the xspublic library of the Xsens MTi ROS 2 driver)
 * from the IMU node, so that the node logic is unit tested on the host without a sensor and
 * without XDA: a test installs its own device with SetDeviceFactory(). CreateXdaDevice() is the
 * implementation on top of XDA (XsensDeviceXda.cpp), which is what CreateXsensDevice() returns
 * unless a factory is installed.
 *
 * Lifecycle of a device: Open() -> Start() -> Stop() -> Close(). Start() and Stop() can be
 * repeated, and Open() can be called again after Close().
 */

#ifndef QC_LIBS_XSENS_IFACE_HPP
#define QC_LIBS_XSENS_IFACE_HPP

#include "QC/Common/QCDefs.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>

namespace QC
{
namespace libs
{
namespace XsensIface
{

/**
 * @brief One output packet of an MTi, reduced to what the IMU node delivers: the fields of a
 * sensor_msgs/Imu, and the sensor time and numbers the sample can be stamped and numbered with.
 *
 * Which fields are present depends on the output configuration of the sensor: an MTi-1 (an IMU)
 * carries no orientation, an MTi-3 (an AHRS) does.
 */
typedef struct XsensPacket
{
    bool hasOrientation = false;                    /**< The filtered orientation */
    double orientation[4] = { 0.0, 0.0, 0.0, 1.0 }; /**< Quaternion x, y, z, w */

    bool hasAngularVelocity = false;               /**< The calibrated rate of turn */
    double angularVelocity[3] = { 0.0, 0.0, 0.0 }; /**< x, y, z in rad/s */

    bool hasLinearAcceleration = false;               /**< The calibrated acceleration */
    double linearAcceleration[3] = { 0.0, 0.0, 0.0 }; /**< x, y, z in m/s^2, gravity included */

    bool hasUtcTime = false; /**< The sensor reports a valid UTC time, see UtcToNs() */
    uint64_t utcTimeNs = 0;  /**< UTC time in nanoseconds since the Unix epoch */

    bool hasSampleTime = false; /**< The sample time of the sensor */
    uint64_t sampleTime = 0;    /**< Ticks of 100 us, not wrapped, see SampleTimeUnwrapper: only the
                                     differences between the packets mean something */

    bool hasPacketCounter = false; /**< The sensor numbers its packets */
    uint16_t packetCounter = 0;    /**< The number of the packet, wraps at 2^16 */
} XsensPacket_t;

/** @brief Which sensor to open, and whether to write its output configuration. */
typedef struct XsensOpenParams
{
    std::string port;      /**< Serial port, e.g. /dev/ttyUSB0. Empty scans for the sensor, see
                                Open(). */
    uint32_t baudrate = 0; /**< Baudrate of the sensor. 0 detects it while scanning. */
    std::string deviceId;  /**< Hexadecimal device id to select one of several sensors, or to check
                                the sensor on port. Empty takes the first MTi found. */
    bool configureOutput = false;  /**< Write the output configuration to the sensor: the
                                        acceleration and the rate of turn (and the orientation of
                                        a sensor with a filter) at outputDataRate. The sensor
                                        keeps it. */
    uint32_t outputDataRate = 100; /**< Output rate in Hz, used with configureOutput */
} XsensOpenParams_t;

/** @brief What Open() found. */
typedef struct XsensDeviceInfo
{
    std::string port;        /**< The serial port the sensor was opened on */
    uint32_t baudrate = 0;   /**< The baudrate of that port */
    std::string deviceId;    /**< Hexadecimal device id */
    std::string productCode; /**< e.g. MTI-630-8A1G6 */
    std::string firmware;    /**< Firmware version, e.g. 1.12.0 */
} XsensDeviceInfo_t;

/** @brief Receives the packets of the sensor, from a thread of the device. */
typedef std::function<void( const XsensPacket_t & )> PacketCallback_t;

/**
 * @brief Receives what goes wrong while the sensor measures, from a thread of the device: the
 * errors it reports, and that it was unplugged or reset.
 */
typedef std::function<void( const std::string & )> ErrorCallback_t;

class XsensDevice
{
public:
    XsensDevice() = default;
    virtual ~XsensDevice() = default;

    XsensDevice( const XsensDevice & ) = delete;
    XsensDevice &operator=( const XsensDevice & ) = delete;
    XsensDevice( XsensDevice && ) = delete;
    XsensDevice &operator=( XsensDevice && ) = delete;

    /**
     * @brief Finds and opens the sensor, and writes its output configuration if asked to. The
     * sensor does not measure yet.
     *
     * With a port, only that port is tried. Without, XDA scans for the sensor: it looks at the USB
     * serial ports of the Xsens and FTDI adapters (/dev/ttyUSB*, and the ttyACM ones that udev
     * tells are Xsens), and never at the on-board UARTs (/dev/ttyS*, /dev/ttyHS*, ...), which a
     * scan could disturb: a sensor on one of them needs its port.
     * @param[in] params Which sensor to open.
     * @param[out] info What was opened.
     * @param[out] errors Why it failed, readable.
     * @return QC_STATUS_OK on success, QC_STATUS_BAD_ARGUMENTS for parameters the sensor interface
     * rejects, QC_STATUS_BAD_STATE if a sensor is already open (which is left as it is), else
     * QC_STATUS_FAIL. After a failure no sensor is open.
     */
    virtual QCStatus_e Open( const XsensOpenParams_t &params, XsensDeviceInfo_t &info,
                             std::string &errors ) = 0;

    /**
     * @brief Puts the sensor in measurement mode. The packets are delivered through @p onPacket,
     * and what goes wrong through @p onError, from a thread of the device.
     * @param[in] onPacket Called for each packet. Must return quickly, it holds back the sensor.
     * @param[in] onError Called for each error.
     * @param[out] errors Why it failed, readable.
     * @return QC_STATUS_OK on success, QC_STATUS_BAD_STATE if no sensor is open or it measures
     * already, else QC_STATUS_FAIL.
     */
    virtual QCStatus_e Start( PacketCallback_t onPacket, ErrorCallback_t onError,
                              std::string &errors ) = 0;

    /**
     * @brief Takes the sensor out of measurement mode. When it returns, no callback is running
     * and none is called any more, whatever the result. Must not be called from a callback.
     * @return QC_STATUS_OK on success, QC_STATUS_BAD_STATE if the sensor does not measure,
     * QC_STATUS_FAIL if the sensor did not confirm that it left the measurement mode: its state is
     * not known then, and the next Start() puts it in the configuration mode first.
     */
    virtual QCStatus_e Stop() = 0;

    /** @brief Closes the sensor, stopping it first if it measures. */
    virtual void Close() = 0;
};

/** @brief Creates a device. */
typedef std::function<std::unique_ptr<XsensDevice>()> DeviceFactory_t;

/** @brief Creates the XDA device, see XsensDeviceXda.cpp. */
std::unique_ptr<XsensDevice> CreateXdaDevice();

/**
 * @brief Installs the factory CreateXsensDevice() uses instead of CreateXdaDevice(), for the unit
 * tests of the IMU node.
 * @param[in] factory The factory, or nullptr to go back to the XDA device.
 */
void SetDeviceFactory( DeviceFactory_t factory );

/** @brief Creates the device the IMU node reads its sensor through. */
std::unique_ptr<XsensDevice> CreateXsensDevice();

}   // namespace XsensIface
}   // namespace libs
}   // namespace QC

#endif   // QC_LIBS_XSENS_IFACE_HPP
