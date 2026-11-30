// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file Imu.hpp
 * @brief The IMU QCNode: an Xsens MTi inertial sensor through the Xsens Device API (XDA).
 *
 * The IMU node is a source node, the QCNode counterpart of the xsens_mti_ros2_driver ROS node. It
 * opens an Xsens MTi sensor (MTi-1 series, MTi-600 series, MTi-G-710, ...) on a serial port,
 * optionally writes the output configuration to it, and delivers, through the
 * QCNodeInit_t::callback, one event per sample, with a QRB::Memory::ImuDescriptor_t (qrb_contracts)
 * at index 0 of the frame descriptor. The descriptor mirrors sensor_msgs/Imu, and is filled as the
 * driver fills its /imu/data topic:
 *
 * | ImuDescriptor_t field   | Content                                    | xsens_mti_ros2_driver |
 * |-------------------------|--------------------------------------------|-----------------------|
 * | orientation             | Quaternion of the filter of the sensor (1) | orientation           |
 * | angular_velocity        | Calibrated rate of turn in rad/s (1)       | angular_velocity      |
 * | linear_acceleration     | Calibrated acceleration in m/s^2, with the | linear_acceleration   |
 * |                         | gravity (1)                                |                       |
 * | *_covariance            | The diagonal is the square of the          | *_stddev parameters   |
 * |                         | configured standard deviation              |                       |
 * | frameId                 | frameId                                    | frame_id              |
 * | timestampNs             | The time of the sample, see timeSource     | header.stamp          |
 * | id                      | The number of the sample, see below        | -                     |
 *
 * (1) A field the sensor does not output, e.g. the orientation of an MTi-1 (an IMU has no filter),
 *     is unknown: the covariance[0] is -1, as in sensor_msgs/Imu, and the value is 0 (the identity
 *     for the orientation). A packet with none of the three is not delivered.
 *
 * What differs from the driver:
 *   - The driver publishes /imu/data only for the sensors with a filter (AHRS, VRU, GNSS/INS). The
 *     node also delivers the samples of an IMU without a filter, e.g. an MTi-1 or MTi-610, with the
 *     orientation unknown.
 *   - The driver takes the orientation covariance of an MTi Sirius or Avior from the packet. The
 *     node always uses orientationStddev.
 *   - The driver estimates the gyroscope bias for 6 seconds after it started, and again at an
 *     interval if asked to. The node does not: keep the sensor still when it starts, or have the
 *     bias estimated with MT Manager.
 *
 * The id of the ImuDescriptor_t (a BufferDescriptor_t field) is the number the sensor gave the
 * packet, its 16-bit packet counter continued over the wrap (with configureDevice the sensor sends
 * it; for a sensor that does not, the node numbers the samples it got, from 0). A gap in the ids is
 * a sample lost between the sensor and the node, counted in lostCount, or one the node dropped
 * because its queue was full, counted in dropCount.
 *
 * Time of the samples (timeSource), as the time_option of the driver. The time base is decided
 * once, with the first sample after Start(), so that the stamps do not step during a run:
 *   - "mti_utc" (default): if the first sample carries a valid UTC time, with its date, time of
 *     day and seconds resolved (a GNSS sensor with a fix), the samples are stamped with the UTC
 *     time of the sensor, and a packet without it follows the sample time of the sensor from the
 *     last UTC time. If it does not, the samples are stamped as with "mti_sample_time" for the
 * whole run, also if the sensor gets its fix later. Stop() and Start() again to take it.
 *   - "mti_sample_time": the sample time counter of the sensor (ticks of 100 us, its wrap handled),
 *     counted from the host time of the first sample, and the host time for a packet without it.
 *     The stamps follow the clock of the sensor, which differs from the one of the host by some
 *     ppm: they drift against the host time by seconds in a day.
 *   - "host": the time the host received the sample.
 * The "clock" tells the clock of the delivered timestamps: "realtime" (CLOCK_REALTIME, the ROS time
 * of the driver) or "monotonic" (CLOCK_MONOTONIC).
 *
 * No buffer is needed: the delivered ImuDescriptor_t is valid during the callback only, and the
 * application copies it if it keeps it. QCNodeInit_t::buffers must be empty.
 * ProcessFrameDescriptor() accepts an ImuDescriptor_t at index 0 and does nothing with it, so an
 * application can give back every delivered descriptor like the descriptors of the other source
 * nodes.
 *
 * Threading: the sensor delivers its packets from a thread of XDA. The node does not run the
 * callback there, which would hold back the sensor: it queues the samples (queueSize, the oldest is
 * dropped when the queue is full and counted in the monitoring) and delivers them from a thread of
 * its own. The callback is called by one thread at a time, in the order of the samples, and
 * should return quickly. It may call ProcessFrameDescriptor(), but not Stop().
 *
 * What the sensor reports besides the samples, its errors (e.g. a data overflow, the baudrate is
 * too low for the output rate), that it was unplugged or reset, is logged and counted in
 * errorCount. The node stays running and counts timeouts: the application sees them in the
 * monitoring.
 *
 * Example static configuration (every field but name and id is optional):
 * @code
 * {
 *   "static": {
 *     "name": "imu0",
 *     "id": 0,
 *     "port": "",                // serial port, e.g. "/dev/ttyUSB0". Empty scans for the USB
 * serial
 *                                // ports of Xsens and FTDI adapters, never the on-board UARTs
 *     "baudrate": 0,             // baudrate of the sensor; 0 detects it while scanning
 *     "deviceId": "",            // hexadecimal device id to select one of several sensors
 *     "frameId": "imu_link",     // frame id of the samples, at most QRB_FRAME_ID_MAX_LEN chars
 *     "configureDevice": false,  // write the output configuration to the sensor
 *     "outputDataRate": 100,     // output rate in Hz, with configureDevice
 *     "timeSource": "mti_utc",   // "mti_utc", "mti_sample_time" or "host"
 *     "clock": "realtime",       // "realtime" or "monotonic"
 *     "orientationStddev": [0.0, 0.0, 0.0],         // rad
 *     "angularVelocityStddev": [0.0, 0.0, 0.0],     // rad/s
 *     "linearAccelerationStddev": [0.0, 0.0, 0.0],  // m/s^2
 *     "queueSize": 32,           // samples queued between the sensor and the callback
 *     "timeoutMs": 1000          // report a timeout after this long without any sample
 *   }
 * }
 * @endcode
 *
 * With configureDevice the node writes the packet counter, the sample time and the UTC time, and
 * the acceleration, the rate of turn and, for a sensor with a filter, the orientation at
 * outputDataRate. The sensor keeps that configuration: it outputs it also after the node, until it
 * is configured again, e.g. with MT Manager. Without configureDevice the sensor outputs what it was
 * configured for, as for the driver's enable_deviceConfig. A rate the sensor cannot do fails
 * Initialize(), which says the rate the sensor did set: XDA does not fail for it, it corrects it.
 *
 * Keys of another type than the one above, e.g. "configureDevice": "true", are rejected, as is a
 * misspelled value. A key the node does not know is ignored.
 */

#ifndef QRB_QC_NODE_IMU_HPP
#define QRB_QC_NODE_IMU_HPP

#include "QC/Node/NodeBase.hpp"
#include "QRB/Memory/Sensor/ImuDescriptor.hpp"

#include <atomic>
#include <memory>
#include <string>

namespace QC
{
namespace Node
{

/**
 * @brief The node type used to register the IMU node with QCNodeFactory.
 *
 * The custom types in use: QC_NODE_TYPE_CUSTOM_0 is the Demo node, CUSTOM_1 the RealSense node,
 * CUSTOM_2 the HCM stream probe node and CUSTOM_3 the HCM IPC adapter node of qrb_ros_adapter,
 * CUSTOM_5 the RobotBase node. The IMU node takes QC_NODE_TYPE_CUSTOM_4. A type registered twice is
 * not an error of the build: in a release build the first one wins, so the application gets the
 * wrong node for the name. Keep the types apart across the repositories.
 */
#define QC_NODE_TYPE_IMU QC_NODE_TYPE_CUSTOM_4

/** @brief The maximum queueSize. */
#define QC_IMU_MAX_QUEUE_SIZE 4096u

/** @brief The maximum timeoutMs, one hour. */
#define QC_IMU_MAX_TIMEOUT_MS 3600000u

/** @brief The time the samples are stamped with, as the time_option of xsens_mti_ros2_driver. */
typedef enum
{
    QC_IMU_TIME_SOURCE_MTI_UTC = 0,     /**< UTC time of the sensor */
    QC_IMU_TIME_SOURCE_MTI_SAMPLE_TIME, /**< Sample time counter of the sensor */
    QC_IMU_TIME_SOURCE_HOST             /**< Time the host received the sample */
} QCImuTimeSource_e;

/** @brief The clock of the delivered timestamps. */
typedef enum
{
    QC_IMU_CLOCK_REALTIME = 0, /**< CLOCK_REALTIME, the ROS time of the driver */
    QC_IMU_CLOCK_MONOTONIC     /**< CLOCK_MONOTONIC */
} QCImuClock_e;

/** @brief The IMU node configuration. */
typedef struct ImuConfig_s : public QCNodeConfigBase_t
{
    std::string port;                 /**< Serial port of the sensor, empty scans for it */
    uint32_t baudrate = 0;            /**< Baudrate of the sensor, 0 detects it */
    std::string deviceId;             /**< Hexadecimal device id, empty takes the first MTi found */
    std::string frameId = "imu_link"; /**< Frame id of the samples */
    bool configureDevice = false;     /**< Write the output configuration to the sensor */
    uint32_t outputDataRate = 100;    /**< Output rate in Hz, with configureDevice */
    QCImuTimeSource_e timeSource = QC_IMU_TIME_SOURCE_MTI_UTC;
    QCImuClock_e clock = QC_IMU_CLOCK_REALTIME;
    double orientationStddev[3] = { 0.0, 0.0, 0.0 };        /**< rad */
    double angularVelocityStddev[3] = { 0.0, 0.0, 0.0 };    /**< rad/s */
    double linearAccelerationStddev[3] = { 0.0, 0.0, 0.0 }; /**< m/s^2 */
    uint32_t queueSize = 32;   /**< Samples queued before the callback */
    uint32_t timeoutMs = 1000; /**< Time without any sample reported as a timeout */
} ImuConfig_t;

/** @brief The IMU node monitoring data. */
typedef struct ImuMonitor_s : public QCNodeMonitoringBase_t
{
    uint64_t sampleCount;     /**< Samples delivered */
    uint64_t dropCount;       /**< Samples dropped as the queue was full */
    uint64_t lostCount;       /**< Samples the sensor numbered that never reached the node */
    uint64_t timeoutCount;    /**< Periods of timeoutMs without any sample */
    uint64_t errorCount;      /**< Errors, disconnections and resets the sensor reported */
    uint64_t lastTimestampNs; /**< Timestamp of the last delivered sample */
} ImuMonitor_t;

class ImuConfig final : public NodeConfigBase
{
public:
    explicit ImuConfig( Logger &logger );
    ~ImuConfig() = default;

    QCStatus_e VerifyAndSet( const std::string config, std::string &errors ) override;
    QCStatus_e GetOptions( std::string &options ) override;
    const QCNodeConfigBase_t &Get() override;

    /** @brief Get the IMU specific configuration. */
    const ImuConfig_t &GetConfig() const { return m_config; }

private:
    ImuConfig_t m_config;
    std::string m_options;
};

class ImuMonitoring final : public QCNodeMonitoringIfs
{
public:
    explicit ImuMonitoring( Logger &logger );
    ~ImuMonitoring() = default;

    QCStatus_e VerifyAndSet( const std::string config, std::string &errors ) override;
    QCStatus_e GetOptions( std::string &options ) override;
    const QCNodeMonitoringBase_t &Get() override;
    uint32_t GetMaximalSize() override;
    uint32_t GetCurrentSize() override;
    QCStatus_e Place( void *ptr, uint32_t &size ) override;

    /* The counters are updated by the threads of the node, so they are atomic. */
    void OnSample( uint64_t timestampNs );
    void IncDrop() { m_dropCount++; }
    void AddLost( uint64_t count ) { m_lostCount += count; }
    void IncTimeout() { m_timeoutCount++; }
    void IncError() { m_errorCount++; }
    void Reset();

private:
    void Snapshot();

    ImuMonitor_t m_data;
    std::atomic<uint64_t> m_sampleCount{ 0 };
    std::atomic<uint64_t> m_dropCount{ 0 };
    std::atomic<uint64_t> m_lostCount{ 0 };
    std::atomic<uint64_t> m_timeoutCount{ 0 };
    std::atomic<uint64_t> m_errorCount{ 0 };
    std::atomic<uint64_t> m_lastTimestampNs{ 0 };
    Logger &m_logger;
};

/* Private implementation, hides the sensor interface from the users of this header. */
class ImuImpl;

class Imu final : public NodeBase
{
public:
    Imu();
    ~Imu();

    Imu( const Imu & ) = delete;
    Imu &operator=( const Imu & ) = delete;
    Imu( Imu && ) = delete;
    Imu &operator=( Imu && ) = delete;

    /**
     * @brief Initializes the node: parses the configuration, finds and opens the sensor, and
     * writes its output configuration if configured to.
     * @param[in] config The JSON configuration, and the event callback (mandatory). No buffers.
     */
    QCStatus_e Initialize( QCNodeInit_t &config ) override;
    QCNodeConfigIfs &GetConfigurationIfs() override;
    QCNodeMonitoringIfs &GetMonitoringIfs() override;

    /** @brief Starts the measurement, samples are then delivered through the callback. */
    QCStatus_e Start() override;

    /**
     * @brief Accepts a delivered ImuDescriptor_t at index 0, which holds no buffer to give back.
     * @param[in] frameDesc The frame descriptor with the ImuDescriptor_t at index 0.
     */
    QCStatus_e ProcessFrameDescriptor( QCFrameDescriptorNodeIfs &frameDesc ) override;

    /**
     * @brief Stops the measurement. Must not be called from the callback.
     * @return QC_STATUS_OK, or QC_STATUS_FAIL if the sensor did not confirm that it left the
     * measurement mode. The node is stopped nevertheless, and can be started again.
     */
    QCStatus_e Stop() override;
    QCStatus_e DeInitialize() override;
    QCObjectState_e GetState() override;

private:
    ImuConfig m_configIfs;
    ImuMonitoring m_monitorIfs;
    std::unique_ptr<ImuImpl> m_pImpl;
};

}   // namespace Node
}   // namespace QC

#endif   // QRB_QC_NODE_IMU_HPP
