// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file SampleImu.cpp
 * @brief Sample for the IMU QCNode, runnable with QCNodeSampleApp (-t Imu).
 *
 * The sample opens an Xsens MTi sensor through the IMU node, the QCNode counterpart of
 * xsens_mti_ros2_driver, and starts it. For every sample delivered through the node callback it:
 *  - prints it, if echo is true (like `ros2 topic echo /imu/data`; one sample out of echo_every);
 *  - measures the rate, if hz is true (like `ros2 topic hz /imu/data`): once a second, and again at
 *    Stop, the average rate, the min/max/std dev of the intervals between the samples as they
 *    arrive, and the window (the number of intervals since Start), e.g.
 *      imu0: imu 100Hz average rate: 99.990  min: 0.009s max: 0.011s std dev: 0.00031s
 *      window: 998   (on one line);
 *  - writes it to imu_file as CSV, if set;
 *  - publishes it on the DataBroker topic imu_topic, if set, as a std::shared_ptr
 *    <QCBufferDescriptorBase_t> holding a copy of the ImuDescriptor_t, for other samples to
 * consume.
 *
 * Attributes:
 *   port         : (optional) serial port of the sensor, default "" (scan for it: the USB serial
 *                  ports of Xsens and FTDI adapters, never the on-board UARTs, which need a port)
 *   baudrate     : (optional) baudrate of the sensor, default 0 (detect it)
 *   device_id    : (optional) hexadecimal device id of the sensor, default "" (the first MTi found)
 *   frame_id     : (optional) frame id of the samples, default imu_link
 *   configure_device : (optional) write the output configuration to the sensor, default false
 *   output_data_rate : (optional) output rate in Hz with configure_device, default 100
 *   time_source  : (optional) mti_utc (default), mti_sample_time or host
 *   clock        : (optional) realtime (default) or monotonic
 *   orientation_stddev, angular_velocity_stddev, linear_acceleration_stddev : (optional) standard
 *                  deviation of the estimate, x,y,z or one value for the 3 axes, default 0
 *   queue_size   : (optional) samples queued between the sensor and the callback, default 32
 *   timeout_ms   : (optional) time without any sample reported as a timeout, default 1000
 *   hz           : (optional) print the rate once a second, default false
 *   echo         : (optional) print the samples, default true, or false with hz
 *   echo_every   : (optional) print one sample out of this many, default 100
 *   imu_topic    : (optional) DataBroker topic, default "" (no publish)
 *   imu_file     : (optional) write every sample to this CSV file, default "" (none):
 *                  index,sample,timestamp_ns,orientation_x,orientation_y,orientation_z,
 *                  orientation_w,gyro_x,gyro_y,gyro_z,accel_x,accel_y,accel_z
 *                  (sample the id of the descriptor, the packet counter of the sensor: a gap is a
 *                  sample lost or dropped; the orientation is the identity if the sensor has
 *                  none; rad/s and m/s^2)
 *   log_level    : (optional) the node log level, default ERROR
 *
 * Examples:
 *   # print the samples of the first MTi found, for 10 seconds
 *   ./bin/qcrun ./bin/QCNodeSampleApp -n imu0 -t Imu -T 10
 *
 *   # an MTi on /dev/ttyUSB0 at 921600 baud, configured to 200 Hz, with the rate measured
 *   ./bin/qcrun ./bin/QCNodeSampleApp -n imu0 -t Imu -k port -v /dev/ttyUSB0 -k baudrate -v 921600
 * \ -k configure_device -v true -k output_data_rate -v 200 -k hz -v true
 *
 *   # record the samples to /tmp/imu.csv
 *   ./bin/qcrun ./bin/QCNodeSampleApp -T 15 -n imu0 -t Imu -k imu_file -v /tmp/imu.csv
 *
 *   # the covariances of the ROS driver (angular_velocity_stddev and linear_acceleration_stddev)
 *   ./bin/qcrun ./bin/QCNodeSampleApp -n imu0 -t Imu -k angular_velocity_stddev -v 0.002 \
 *     -k linear_acceleration_stddev -v 0.01,0.01,0.02
 *
 *   # publish the samples for other samples
 *   ./bin/qcrun ./bin/QCNodeSampleApp -n imu0 -t Imu -k imu_topic -v /imu/data
 */

#include "QC/Node/Imu.hpp"
#include "QC/sample/SampleIF.hpp"
#include "QRB/Memory/Sensor/ImuDescriptor.hpp"

#include <algorithm>
#include <chrono>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace QC
{
namespace sample
{

using namespace QC::Node;

/** @brief What the sample publishes over the DataBroker: a copy of the descriptor. */
typedef std::shared_ptr<QCBufferDescriptorBase_t> DescriptorRef_t;

class SampleImu : public SampleIF
{
public:
    SampleImu() = default;
    ~SampleImu() = default;

    QCStatus_e Init( std::string name, SampleConfig_t &config ) override;
    QCStatus_e Start() override;
    QCStatus_e Stop() override;
    QCStatus_e Deinit() override;

private:
    QCStatus_e GetStddev( SampleConfig_t &config, const std::string &key,
                          const std::string &nodeKey, DataTree &dt );
    void OnEvent( const QCNodeEventInfo_t &eventInfo );
    void OnImu( const QRB::Memory::ImuDescriptor_t &imu );
    void EchoImu( const QRB::Memory::ImuDescriptor_t &imu );
    void OnRate();
    void PrintRate();

    /** @brief The rate, from the arrival times of the samples, as ros2 topic hz. */
    struct RateStats
    {
        bool bHaveLast = false;
        std::chrono::steady_clock::time_point last;
        uint64_t intervals = 0;
        double sum = 0.0; /* seconds */
        double sumSq = 0.0;
        double min = 0.0;
        double max = 0.0;

        void Reset();
        void Add( std::chrono::steady_clock::time_point now );
        void Print( const std::string &sampleName, const std::string &label ) const;
    };

private:
    std::unique_ptr<QCNodeIfs> m_node;

    bool m_bEcho = true;
    bool m_bHz = false;
    uint64_t m_echoEvery = 100;
    std::string m_rateLabel = "imu";
    /* Updated from the node callback, which the node serializes, and printed from it. */
    RateStats m_rate;
    std::chrono::steady_clock::time_point m_lastRatePrint;
    uint64_t m_imuCount = 0;

    DataPublisher<DescriptorRef_t> m_imuPub;
    bool m_bImuPub = false;
    /* imu_file: written from the node callback, which the node serializes. */
    FILE *m_pImuFile = nullptr;
};

QCStatus_e SampleImu::GetStddev( SampleConfig_t &config, const std::string &key,
                                 const std::string &nodeKey, DataTree &dt )
{
    QCStatus_e ret = QC_STATUS_OK;
    const std::string text = Get( config, key, "" );

    if ( false == text.empty() )
    {
        std::vector<double> values;
        size_t begin = 0;

        // x,y,z, or one value for the 3 axes.
        while ( ( QC_STATUS_OK == ret ) && ( begin <= text.size() ) )
        {
            const size_t end = std::min( text.find( ',', begin ), text.size() );
            const std::string item = text.substr( begin, end - begin );
            size_t used = 0;

            try
            {
                values.push_back( std::stod( item, &used ) );
            }
            catch ( const std::exception & )
            {
                used = 0;
            }
            if ( ( 0 == used ) || ( used != item.size() ) )
            {
                QC_ERROR( "%s: '%s' is not a number", key.c_str(), item.c_str() );
                ret = QC_STATUS_BAD_ARGUMENTS;
            }
            begin = end + 1;
        }

        if ( ( QC_STATUS_OK == ret ) && ( 1u == values.size() ) )
        {
            values.resize( 3, values[0] );
        }
        if ( ( QC_STATUS_OK == ret ) && ( 3u != values.size() ) )
        {
            QC_ERROR( "%s must be one value or x,y,z, got '%s'", key.c_str(), text.c_str() );
            ret = QC_STATUS_BAD_ARGUMENTS;
        }
        if ( QC_STATUS_OK == ret )
        {
            dt.Set( "static." + nodeKey, values );
        }
    }

    return ret;
}

QCStatus_e SampleImu::Init( std::string name, SampleConfig_t &config )
{
    QCStatus_e ret = SampleIF::Init( name, QC_NODE_TYPE_IMU );
    DataTree dt;

    if ( QC_STATUS_OK == ret )
    {
        m_bHz = Get( config, "hz", false );
        m_bEcho = Get( config, "echo", !m_bHz );
        m_echoEvery = std::max<uint32_t>( 1u, Get( config, "echo_every", (uint32_t) 100 ) );
        const bool bConfigure = Get( config, "configure_device", false );
        const uint32_t outputDataRate = Get( config, "output_data_rate", (uint32_t) 100 );

        // The configured rate printed with the measured one.
        m_rateLabel = bConfigure ? "imu " + std::to_string( outputDataRate ) + "Hz"
                                 : std::string( "imu" );

        dt.Set<std::string>( "static.name", name );
        dt.Set<uint32_t>( "static.id", m_nodeId.id );
        dt.Set<std::string>( "static.logLevel", Get( config, "log_level", "ERROR" ) );
        dt.Set<std::string>( "static.port", Get( config, "port", "" ) );
        dt.Set<uint32_t>( "static.baudrate", Get( config, "baudrate", (uint32_t) 0 ) );
        dt.Set<std::string>( "static.deviceId", Get( config, "device_id", "" ) );
        dt.Set<std::string>( "static.frameId", Get( config, "frame_id", "imu_link" ) );
        dt.Set<bool>( "static.configureDevice", bConfigure );
        dt.Set<uint32_t>( "static.outputDataRate", outputDataRate );
        dt.Set<std::string>( "static.timeSource", Get( config, "time_source", "mti_utc" ) );
        dt.Set<std::string>( "static.clock", Get( config, "clock", "realtime" ) );
        dt.Set<uint32_t>( "static.queueSize", Get( config, "queue_size", (uint32_t) 32 ) );
        dt.Set<uint32_t>( "static.timeoutMs", Get( config, "timeout_ms", (uint32_t) 1000 ) );

        ret = GetStddev( config, "orientation_stddev", "orientationStddev", dt );
        if ( QC_STATUS_OK == ret )
        {
            ret = GetStddev( config, "angular_velocity_stddev", "angularVelocityStddev", dt );
        }
        if ( QC_STATUS_OK == ret )
        {
            ret = GetStddev( config, "linear_acceleration_stddev", "linearAccelerationStddev", dt );
        }

        const std::string imuTopic = Get( config, "imu_topic", "" );
        if ( ( QC_STATUS_OK == ret ) && ( false == imuTopic.empty() ) )
        {
            ret = m_imuPub.Init( name, imuTopic );
            m_bImuPub = ( QC_STATUS_OK == ret );
        }

        const std::string imuFile = Get( config, "imu_file", "" );
        if ( ( QC_STATUS_OK == ret ) && ( false == imuFile.empty() ) )
        {
            m_pImuFile = fopen( imuFile.c_str(), "w" );
            if ( nullptr == m_pImuFile )
            {
                QC_ERROR( "failed to create imu_file %s", imuFile.c_str() );
                ret = QC_STATUS_FAIL;
            }
            else
            {
                fprintf( m_pImuFile, "index,sample,timestamp_ns,orientation_x,orientation_y,"
                                     "orientation_z,orientation_w,gyro_x,gyro_y,gyro_z,accel_x,"
                                     "accel_y,accel_z\n" );
            }
        }
    }

    if ( QC_STATUS_OK == ret )
    {
        ret = QCNodeFactory::CreateNode( QC_NODE_TYPE_IMU, m_node );
        if ( QC_STATUS_OK != ret )
        {
            QC_ERROR( "failed to create the IMU node: %d", ret );
        }
    }

    if ( QC_STATUS_OK == ret )
    {
        QCNodeInit_t nodeInit;
        nodeInit.config = dt.Dump();
        nodeInit.callback = std::bind( &SampleImu::OnEvent, this, std::placeholders::_1 );

        ret = m_node->Initialize( nodeInit );
        if ( QC_STATUS_OK != ret )
        {
            QC_ERROR( "failed to initialize the IMU node: %d", ret );
        }
    }

    if ( QC_STATUS_OK != ret )
    {
        m_node.reset();
        if ( nullptr != m_pImuFile )
        {
            (void) fclose( m_pImuFile );
            m_pImuFile = nullptr;
        }
    }

    return ret;
}

QCStatus_e SampleImu::Start()
{
    m_imuCount = 0;
    m_rate.Reset();
    m_lastRatePrint = std::chrono::steady_clock::now();
    QCStatus_e ret = m_node->Start();

    if ( QC_STATUS_OK != ret )
    {
        QC_ERROR( "failed to start the IMU node: %d", ret );
    }

    return ret;
}

void SampleImu::OnEvent( const QCNodeEventInfo_t &eventInfo )
{
    QCBufferDescriptorBase_t &bufDesc = eventInfo.frameDesc.GetBuffer( 0 );
    const auto *pImu = dynamic_cast<const QRB::Memory::ImuDescriptor_t *>( &bufDesc );

    if ( QC_STATUS_OK != eventInfo.status )
    {
        QC_ERROR( "IMU event error: %d", eventInfo.status );
    }
    else if ( nullptr != pImu )
    {
        OnImu( *pImu );
    }
    else
    {
        QC_ERROR( "unexpected IMU event buffer" );
    }
}

void SampleImu::OnImu( const QRB::Memory::ImuDescriptor_t &imu )
{
    m_imuCount++;
    if ( m_bHz )
    {
        OnRate();
    }
    if ( m_bEcho && ( 0 == ( ( m_imuCount - 1 ) % m_echoEvery ) ) ) /* the first, then every n-th */
    {
        EchoImu( imu );
    }

    if ( nullptr != m_pImuFile )
    {
        fprintf( m_pImuFile,
                 "%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%.9f,%.9f,%.9f,%.9f,%.6f,%.6f,%.6f,%.6f,%.6f,"
                 "%.6f\n",
                 m_imuCount, imu.id, imu.timestampNs, imu.orientation.x, imu.orientation.y,
                 imu.orientation.z, imu.orientation.w, imu.angular_velocity.x,
                 imu.angular_velocity.y, imu.angular_velocity.z, imu.linear_acceleration.x,
                 imu.linear_acceleration.y, imu.linear_acceleration.z );
    }

    if ( m_bImuPub )
    {
        // The delivered sample is valid during the callback only: publish a copy.
        DescriptorRef_t descriptor = std::make_shared<QRB::Memory::ImuDescriptor_t>( imu );
        (void) m_imuPub.Publish( descriptor );
    }
}

void SampleImu::EchoImu( const QRB::Memory::ImuDescriptor_t &imu )
{
    const uint64_t nsPerSec = 1000000000u;
    const bool bOrientation = ( imu.orientation_covariance[0] >= 0.0 );
    char orientation[96] = "unknown";

    if ( bOrientation )
    {
        (void) snprintf( orientation, sizeof( orientation ), "(%.4f, %.4f, %.4f, %.4f)",
                         imu.orientation.x, imu.orientation.y, imu.orientation.z,
                         imu.orientation.w );
    }
    printf( "%s: imu stamp %" PRIu64 ".%09" PRIu64 " %s orientation %s angular_velocity "
            "(%.4f, %.4f, %.4f) linear_acceleration (%.4f, %.4f, %.4f), sample %" PRIu64 "\n",
            m_name.c_str(), imu.timestampNs / nsPerSec, imu.timestampNs % nsPerSec,
            imu.frameId.CStr(), orientation, imu.angular_velocity.x, imu.angular_velocity.y,
            imu.angular_velocity.z, imu.linear_acceleration.x, imu.linear_acceleration.y,
            imu.linear_acceleration.z, imu.id );
}

void SampleImu::RateStats::Reset()
{
    bHaveLast = false;
    intervals = 0;
    sum = 0.0;
    sumSq = 0.0;
    min = 0.0;
    max = 0.0;
}

void SampleImu::RateStats::Add( std::chrono::steady_clock::time_point now )
{
    if ( bHaveLast )
    {
        const double dt = std::chrono::duration<double>( now - last ).count();
        min = ( 0 == intervals ) ? dt : std::min( min, dt );
        max = ( 0 == intervals ) ? dt : std::max( max, dt );
        sum += dt;
        sumSq += dt * dt;
        intervals++;
    }
    last = now;
    bHaveLast = true;
}

void SampleImu::RateStats::Print( const std::string &sampleName, const std::string &label ) const
{
    if ( intervals > 0 )
    {
        const double mean = sum / static_cast<double>( intervals );
        const double variance =
                std::max( 0.0, sumSq / static_cast<double>( intervals ) - mean * mean );
        printf( "%s: %-16s average rate: %.3f\tmin: %.3fs max: %.3fs std dev: %.5fs "
                "window: %" PRIu64 "\n",
                sampleName.c_str(), label.c_str(), ( mean > 0.0 ) ? 1.0 / mean : 0.0, min, max,
                std::sqrt( variance ), intervals );
    }
}

void SampleImu::OnRate()
{
    const auto now = std::chrono::steady_clock::now();
    m_rate.Add( now );
    if ( ( now - m_lastRatePrint ) >= std::chrono::seconds( 1 ) )
    {
        m_lastRatePrint = now;
        PrintRate();
    }
}

void SampleImu::PrintRate()
{
    m_rate.Print( m_name, m_rateLabel );
    fflush( stdout );
}

QCStatus_e SampleImu::Stop()
{
    QCStatus_e ret = m_node->Stop();

    // Drop the descriptors still queued for the subscribers.
    m_imuPub.Clear();
    if ( nullptr != m_pImuFile )
    {
        // The node is stopped: no callback writes any more.
        fflush( m_pImuFile );
    }

    if ( m_bHz )
    {
        // The node is stopped: no callback updates the rate any more.
        PrintRate();
    }

    if ( QC_STATUS_OK == ret )
    {
        ImuMonitor_t monitor{};
        uint32_t size = sizeof( monitor );
        if ( QC_STATUS_OK == m_node->GetMonitoringIfs().Place( &monitor, size ) )
        {
            printf( "%s: imu %" PRIu64 " (dropped %" PRIu64 ", lost %" PRIu64 "), timeouts %" PRIu64
                    ", errors %" PRIu64 "\n",
                    m_name.c_str(), monitor.sampleCount, monitor.dropCount, monitor.lostCount,
                    monitor.timeoutCount, monitor.errorCount );
        }
    }
    else
    {
        QC_ERROR( "failed to stop the IMU node: %d", ret );
    }

    return ret;
}

QCStatus_e SampleImu::Deinit()
{
    QCStatus_e ret = m_node->DeInitialize();
    if ( QC_STATUS_OK != ret )
    {
        QC_ERROR( "failed to deinitialize the IMU node: %d", ret );
    }

    m_node.reset();
    if ( nullptr != m_pImuFile )
    {
        (void) fclose( m_pImuFile );
        m_pImuFile = nullptr;
    }

    return ret;
}

REGISTER_SAMPLE( Imu, SampleImu );

}   // namespace sample
}   // namespace QC
