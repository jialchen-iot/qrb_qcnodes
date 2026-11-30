// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

// Unit tests of the IMU QCNode, which run on the host: the Xsens sensor is the scripted
// MockXsensDevice (installed with SetDeviceFactory()), so neither a sensor nor XDA is needed.
//
// Cases are grouped by concern through the suite name rather than by fixture, matching the other
// node tests:
//
//   NodeImu              behaviour of the node against the packets of a sensor
//   NodeImuConfig        parsing of the configuration, and rejection of invalid configuration
//   NodeImuStateMachine  lifecycle calls, also those made out of order

#include "gtest/gtest.h"

#include "ImuImpl.hpp"
#include "MockXsensDevice.hpp"
#include "QC/Node/Imu.hpp"
#include "XsensTime.hpp"

#include <time.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using namespace QC;
using namespace QC::Node;
using namespace QC::test;
using libs::XsensIface::SampleTimeUnwrapper;
using libs::XsensIface::UtcToNs;
using libs::XsensIface::XsensPacket_t;
using QRB::Memory::ImuDescriptor_t;

namespace
{

constexpr int kWaitMs = 5000;
constexpr int64_t kNsPerMs = 1000000;

int64_t ClockNs( clockid_t clock )
{
    struct timespec ts = {};
    (void) clock_gettime( clock, &ts );
    return static_cast<int64_t>( ts.tv_sec ) * 1000000000LL + static_cast<int64_t>( ts.tv_nsec );
}

/** @brief A packet with the three estimates and both times. */
XsensPacket_t FullPacket()
{
    XsensPacket_t packet;
    packet.hasOrientation = true;
    packet.orientation[0] = 0.1;
    packet.orientation[1] = 0.2;
    packet.orientation[2] = 0.3;
    packet.orientation[3] = 0.9;
    packet.hasAngularVelocity = true;
    packet.angularVelocity[0] = 0.01;
    packet.angularVelocity[1] = -0.02;
    packet.angularVelocity[2] = 0.03;
    packet.hasLinearAcceleration = true;
    packet.linearAcceleration[0] = 0.5;
    packet.linearAcceleration[1] = -0.25;
    packet.linearAcceleration[2] = 9.81;
    packet.hasUtcTime = true;
    packet.utcTimeNs = 1700000000123456789ULL;
    packet.hasSampleTime = true;
    packet.sampleTime = 1000;
    return packet;
}

/** @brief A packet of an IMU, without a filter: acceleration and rate of turn, no orientation. */
XsensPacket_t ImuOnlyPacket()
{
    XsensPacket_t packet = FullPacket();
    packet.hasOrientation = false;
    return packet;
}

/** @brief A packet with sample time only. */
XsensPacket_t SampleTimePacket( uint64_t sampleTime )
{
    XsensPacket_t packet = ImuOnlyPacket();
    packet.hasUtcTime = false;
    packet.sampleTime = sampleTime;
    return packet;
}

/** @brief A packet the sensor numbered. */
XsensPacket_t CountedPacket( uint16_t packetCounter )
{
    XsensPacket_t packet = FullPacket();
    packet.hasPacketCounter = true;
    packet.packetCounter = packetCounter;
    return packet;
}

/** @brief The JSON configuration of a node, by default the minimal one. */
class ConfigBuilder
{
public:
    ConfigBuilder()
    {
        m_dt.Set<std::string>( "static.name", "imu0" );
        m_dt.Set<uint32_t>( "static.id", 0 );
    }

    template<typename T>
    ConfigBuilder &Set( const std::string &key, T value )
    {
        m_dt.Set<T>( "static." + key, value );
        return *this;
    }

    ConfigBuilder &SetArray( const std::string &key, std::vector<double> values )
    {
        m_dt.Set( "static." + key, values );
        return *this;
    }

    std::string Dump() { return m_dt.Dump(); }

private:
    DataTree m_dt;
};

/** @brief Collects the events of a node, and can hold the callback back. */
class Collector
{
public:
    QCNodeEventCallBack_t Callback()
    {
        return [this]( const QCNodeEventInfo_t &info ) { OnEvent( info ); };
    }

    /** @brief Waits until @p count samples were delivered. */
    bool WaitForSamples( size_t count, int timeoutMs = kWaitMs )
    {
        std::unique_lock<std::mutex> lock( m_lock );
        return m_cv.wait_for( lock, std::chrono::milliseconds( timeoutMs ),
                              [this, count]() { return m_samples.size() >= count; } );
    }

    std::vector<ImuDescriptor_t> Samples()
    {
        std::lock_guard<std::mutex> lock( m_lock );
        return m_samples;
    }

    size_t Count()
    {
        std::lock_guard<std::mutex> lock( m_lock );
        return m_samples.size();
    }

    /** @brief When each sample reached the callback. */
    std::vector<std::chrono::steady_clock::time_point> Arrivals()
    {
        std::lock_guard<std::mutex> lock( m_lock );
        return m_arrivals;
    }

    /** @brief The callback blocks after it recorded a sample, until Open(). */
    void Close()
    {
        std::lock_guard<std::mutex> lock( m_lock );
        m_bGateClosed = true;
    }

    void Open()
    {
        {
            std::lock_guard<std::mutex> lock( m_lock );
            m_bGateClosed = false;
        }
        m_cv.notify_all();
    }

    /* The first event, for the checks of the event info. */
    QCStatus_e firstStatus = QC_STATUS_FAIL;
    QCObjectState_e firstState = QC_OBJECT_STATE_INITIAL;
    QCNodeID_t firstNode;
    size_t unexpected = 0;

private:
    void OnEvent( const QCNodeEventInfo_t &info )
    {
        const auto *pImu = dynamic_cast<const ImuDescriptor_t *>( &info.frameDesc.GetBuffer( 0 ) );
        std::unique_lock<std::mutex> lock( m_lock );

        if ( nullptr == pImu )
        {
            unexpected++;
        }
        else
        {
            if ( m_samples.empty() )
            {
                firstStatus = info.status;
                firstState = info.state;
                firstNode = info.node;
            }
            m_samples.push_back( *pImu );
            m_arrivals.push_back( std::chrono::steady_clock::now() );
        }
        m_cv.notify_all();
        m_cv.wait( lock, [this]() { return false == m_bGateClosed; } );
    }

    std::mutex m_lock;
    std::condition_variable m_cv;
    std::vector<ImuDescriptor_t> m_samples;
    std::vector<std::chrono::steady_clock::time_point> m_arrivals;
    bool m_bGateClosed = false;
};

/** @brief Initializes and starts a node. */
void StartNode( Imu &node, ConfigBuilder &config, Collector &collector )
{
    QCNodeInit_t init;
    init.config = config.Dump();
    init.callback = collector.Callback();

    ASSERT_EQ( QC_STATUS_OK, node.Initialize( init ) );
    ASSERT_EQ( QC_OBJECT_STATE_READY, node.GetState() );
    ASSERT_EQ( QC_STATUS_OK, node.Start() );
    ASSERT_EQ( QC_OBJECT_STATE_RUNNING, node.GetState() );
}

void StopNode( Imu &node )
{
    ASSERT_EQ( QC_STATUS_OK, node.Stop() );
    ASSERT_EQ( QC_OBJECT_STATE_READY, node.GetState() );
    ASSERT_EQ( QC_STATUS_OK, node.DeInitialize() );
    ASSERT_EQ( QC_OBJECT_STATE_INITIAL, node.GetState() );
}

/**
 * @brief Runs a node over @p packets: initializes, starts, feeds them from the calling thread (the
 * thread of the sensor), waits for every sample, stops and deinitializes.
 */
void RunNode( ConfigBuilder &config, ScopedMockSensor &sensor,
              const std::vector<XsensPacket_t> &packets, std::vector<ImuDescriptor_t> &samples )
{
    Imu node;
    Collector collector;

    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    for ( const XsensPacket_t &packet : packets )
    {
        ASSERT_TRUE( sensor->EmitPacket( packet ) );
    }
    ASSERT_TRUE( collector.WaitForSamples( packets.size() ) );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );
    samples = collector.Samples();
    ASSERT_EQ( packets.size(), samples.size() );
}

ImuMonitor_t Monitor( Imu &node )
{
    ImuMonitor_t monitor{};
    uint32_t size = sizeof( monitor );
    EXPECT_EQ( QC_STATUS_OK, node.GetMonitoringIfs().Place( &monitor, size ) );
    EXPECT_EQ( sizeof( monitor ), size );
    return monitor;
}

}   // namespace

// ---------------------------------------------------------------------------
// Configuration
//
// The configuration is parsed by ImuConfig, checked here directly. Each invalid value is rejected
// with a readable error, and leaves the configuration of the node as it was.
// ---------------------------------------------------------------------------

/**
 * @brief The minimal configuration: only the defaults are set
 * @coverage ImuConfig.cpp, defaults
 */
TEST( NodeImuConfig, Defaults )
{
    Logger logger;
    ImuConfig config( logger );
    ConfigBuilder builder;
    std::string errors;

    ASSERT_EQ( QC_STATUS_OK, config.VerifyAndSet( builder.Dump(), errors ) ) << errors;
    const ImuConfig_t &cfg = config.GetConfig();

    EXPECT_EQ( "imu0", cfg.nodeId.name );
    EXPECT_EQ( 0u, cfg.nodeId.id );
    EXPECT_EQ( QC_NODE_TYPE_IMU, cfg.nodeId.type );
    EXPECT_EQ( "", cfg.port );
    EXPECT_EQ( 0u, cfg.baudrate );
    EXPECT_EQ( "", cfg.deviceId );
    EXPECT_EQ( "imu_link", cfg.frameId );
    EXPECT_FALSE( cfg.configureDevice );
    EXPECT_EQ( 100u, cfg.outputDataRate );
    EXPECT_EQ( QC_IMU_TIME_SOURCE_MTI_UTC, cfg.timeSource );
    EXPECT_EQ( QC_IMU_CLOCK_REALTIME, cfg.clock );
    for ( int i = 0; i < 3; i++ )
    {
        EXPECT_EQ( 0.0, cfg.orientationStddev[i] );
        EXPECT_EQ( 0.0, cfg.angularVelocityStddev[i] );
        EXPECT_EQ( 0.0, cfg.linearAccelerationStddev[i] );
    }
    EXPECT_EQ( 32u, cfg.queueSize );
    EXPECT_EQ( 1000u, cfg.timeoutMs );
}

/**
 * @brief Every field set
 * @coverage ImuConfig.cpp, parsing of each field
 */
TEST( NodeImuConfig, EveryField )
{
    Logger logger;
    ImuConfig config( logger );
    ConfigBuilder builder;
    std::string errors;

    builder.Set<std::string>( "port", "/dev/ttyUSB1" )
            .Set<uint32_t>( "baudrate", 921600 )
            .Set<std::string>( "deviceId", "00800210C2" )
            .Set<std::string>( "frameId", "imu_front" )
            .Set<bool>( "configureDevice", true )
            .Set<uint32_t>( "outputDataRate", 200 )
            .Set<std::string>( "timeSource", "mti_sample_time" )
            .Set<std::string>( "clock", "monotonic" )
            .SetArray( "orientationStddev", { 0.1, 0.2, 0.3 } )
            .SetArray( "angularVelocityStddev", { 0.01, 0.02, 0.03 } )
            .SetArray( "linearAccelerationStddev", { 0.4, 0.5, 0.6 } )
            .Set<uint32_t>( "queueSize", 8 )
            .Set<uint32_t>( "timeoutMs", 250 );

    ASSERT_EQ( QC_STATUS_OK, config.VerifyAndSet( builder.Dump(), errors ) ) << errors;
    const ImuConfig_t &cfg = config.GetConfig();

    EXPECT_EQ( "/dev/ttyUSB1", cfg.port );
    EXPECT_EQ( 921600u, cfg.baudrate );
    EXPECT_EQ( "00800210C2", cfg.deviceId );
    EXPECT_EQ( "imu_front", cfg.frameId );
    EXPECT_TRUE( cfg.configureDevice );
    EXPECT_EQ( 200u, cfg.outputDataRate );
    EXPECT_EQ( QC_IMU_TIME_SOURCE_MTI_SAMPLE_TIME, cfg.timeSource );
    EXPECT_EQ( QC_IMU_CLOCK_MONOTONIC, cfg.clock );
    EXPECT_DOUBLE_EQ( 0.1, cfg.orientationStddev[0] );
    EXPECT_DOUBLE_EQ( 0.2, cfg.orientationStddev[1] );
    EXPECT_DOUBLE_EQ( 0.3, cfg.orientationStddev[2] );
    EXPECT_DOUBLE_EQ( 0.01, cfg.angularVelocityStddev[0] );
    EXPECT_DOUBLE_EQ( 0.03, cfg.angularVelocityStddev[2] );
    EXPECT_DOUBLE_EQ( 0.4, cfg.linearAccelerationStddev[0] );
    EXPECT_DOUBLE_EQ( 0.6, cfg.linearAccelerationStddev[2] );
    EXPECT_EQ( 8u, cfg.queueSize );
    EXPECT_EQ( 250u, cfg.timeoutMs );
}

/**
 * @brief The time sources by name
 * @coverage ImuConfig.cpp, timeSource
 */
TEST( NodeImuConfig, TimeSources )
{
    const struct
    {
        const char *name;
        QCImuTimeSource_e expected;
    } cases[] = { { "mti_utc", QC_IMU_TIME_SOURCE_MTI_UTC },
                  { "mti_sample_time", QC_IMU_TIME_SOURCE_MTI_SAMPLE_TIME },
                  { "host", QC_IMU_TIME_SOURCE_HOST } };

    for ( const auto &c : cases )
    {
        Logger logger;
        ImuConfig config( logger );
        ConfigBuilder builder;
        std::string errors;

        builder.Set<std::string>( "timeSource", c.name );
        ASSERT_EQ( QC_STATUS_OK, config.VerifyAndSet( builder.Dump(), errors ) ) << c.name;
        EXPECT_EQ( c.expected, config.GetConfig().timeSource ) << c.name;
    }
}

/**
 * @brief The options the node tells, a JSON object with every configuration field
 * @coverage ImuConfig.cpp, GetOptions
 */
TEST( NodeImuConfig, Options )
{
    Logger logger;
    ImuConfig config( logger );
    std::string options;

    ASSERT_EQ( QC_STATUS_OK, config.GetOptions( options ) );
    DataTree dt;
    std::string errors;
    ASSERT_EQ( QC_STATUS_OK, dt.Load( options, errors ) ) << errors;
    for ( const char *key :
          { "static.name", "static.id", "static.port", "static.baudrate", "static.deviceId",
            "static.frameId", "static.configureDevice", "static.outputDataRate",
            "static.timeSource", "static.clock", "static.orientationStddev",
            "static.angularVelocityStddev", "static.linearAccelerationStddev", "static.queueSize",
            "static.timeoutMs" } )
    {
        EXPECT_TRUE( dt.Exists( key ) ) << key;
    }
}

/**
 * @brief Configuration that must be rejected, one value at a time
 * @coverage ImuConfig.cpp, validation of each field
 */
TEST( NodeImuConfig, InvalidValues )
{
    const struct
    {
        const char *what;
        const char *json;
    } cases[] = {
            { "no static section", R"({ "name": "imu0", "id": 0 })" },
            { "empty name", R"({ "static": { "name": "", "id": 0 } })" },
            { "no id", R"({ "static": { "name": "imu0" } })" },
            { "id above 255", R"({ "static": { "name": "imu0", "id": 256 } })" },
            { "empty frame id", R"({ "static": { "name": "imu0", "id": 0, "frameId": "" } })" },
            { "frame id of 64 characters",
              R"({ "static": { "name": "imu0", "id": 0, "frameId": "0123456789012345678901234567890123456789012345678901234567890123" } })" },
            { "output rate 0",
              R"({ "static": { "name": "imu0", "id": 0, "outputDataRate": 0 } })" },
            { "output rate above 65535",
              R"({ "static": { "name": "imu0", "id": 0, "outputDataRate": 65536 } })" },
            { "queue size 0", R"({ "static": { "name": "imu0", "id": 0, "queueSize": 0 } })" },
            { "queue size above the maximum",
              R"({ "static": { "name": "imu0", "id": 0, "queueSize": 4097 } })" },
            { "timeout 0", R"({ "static": { "name": "imu0", "id": 0, "timeoutMs": 0 } })" },
            { "unknown time source",
              R"({ "static": { "name": "imu0", "id": 0, "timeSource": "gps" } })" },
            { "unknown clock",
              R"({ "static": { "name": "imu0", "id": 0, "clock": "boottime" } })" },
            { "stddev as a scalar",
              R"({ "static": { "name": "imu0", "id": 0, "linearAccelerationStddev": 0.1 } })" },
            { "stddev of 2 values",
              R"({ "static": { "name": "imu0", "id": 0, "angularVelocityStddev": [0.1, 0.1] } })" },
            { "stddev of 4 values",
              R"({ "static": { "name": "imu0", "id": 0, "orientationStddev": [0.1, 0.1, 0.1, 0.1] } })" },
            { "negative stddev",
              R"({ "static": { "name": "imu0", "id": 0, "orientationStddev": [0.1, -0.1, 0.1] } })" },
            { "stddev of strings",
              R"({ "static": { "name": "imu0", "id": 0, "orientationStddev": ["a", "b", "c"] } })" },
            { "boolean as a string",
              R"({ "static": { "name": "imu0", "id": 0, "configureDevice": "true" } })" },
            { "boolean as a number",
              R"({ "static": { "name": "imu0", "id": 0, "configureDevice": 1 } })" },
            { "device id as a number",
              R"({ "static": { "name": "imu0", "id": 0, "deviceId": 12345678 } })" },
            { "port as a number", R"({ "static": { "name": "imu0", "id": 0, "port": 7 } })" },
            { "time source as a number",
              R"({ "static": { "name": "imu0", "id": 0, "timeSource": 2 } })" },
            { "clock as null", R"({ "static": { "name": "imu0", "id": 0, "clock": null } })" },
            { "frame id as a number",
              R"({ "static": { "name": "imu0", "id": 0, "frameId": 12 } })" },
            { "baudrate as a string",
              R"({ "static": { "name": "imu0", "id": 0, "baudrate": "115200" } })" },
            { "output rate as a string",
              R"({ "static": { "name": "imu0", "id": 0, "outputDataRate": "fast" } })" },
            { "id as a string", R"({ "static": { "name": "imu0", "id": "0" } })" },
            { "negative id", R"({ "static": { "name": "imu0", "id": -1 } })" },
            { "negative timeout", R"({ "static": { "name": "imu0", "id": 0, "timeoutMs": -1 } })" },
            { "timeout above the maximum",
              R"({ "static": { "name": "imu0", "id": 0, "timeoutMs": 3600001 } })" },
            { "number that does not fit a double (DataTree::Load throws for it)",
              R"({ "static": { "name": "imu0", "id": 0, "timeoutMs": 1e999 } })" },
            { "not JSON", "{ static" },
    };

    for ( const auto &c : cases )
    {
        Logger logger;
        ImuConfig config( logger );
        std::string errors;

        EXPECT_NE( QC_STATUS_OK, config.VerifyAndSet( c.json, errors ) ) << c.what;
        EXPECT_FALSE( errors.empty() ) << c.what;
    }
}

/**
 * @brief A value of the wrong type says which key it is, and the limits themselves are valid
 * @coverage ImuConfig.cpp, GetTyped
 */
TEST( NodeImuConfig, WrongTypeNamesTheKey )
{
    Logger logger;
    ImuConfig config( logger );
    std::string errors;

    EXPECT_NE( QC_STATUS_OK,
               config.VerifyAndSet(
                       R"({ "static": { "name": "imu0", "id": 0, "configureDevice": "true" } })",
                       errors ) );
    EXPECT_NE( std::string::npos, errors.find( "configureDevice" ) ) << errors;
    EXPECT_NE( std::string::npos, errors.find( "wrong type" ) ) << errors;

    Logger logger2;
    ImuConfig limits( logger2 );
    EXPECT_EQ( QC_STATUS_OK,
               limits.VerifyAndSet( R"({ "static": { "name": "imu0", "id": 255, "queueSize": 4096,
                                         "timeoutMs": 3600000, "outputDataRate": 65535 } })",
                                    errors ) )
            << errors;
    EXPECT_EQ( 255u, limits.GetConfig().nodeId.id );
}

/**
 * @brief An invalid configuration leaves the node uninitialized, and a valid one still works
 * @coverage Imu.cpp, Initialize with a configuration error
 */
TEST( NodeImuConfig, InvalidConfigKeepsTheNodeUninitialized )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    QCNodeInit_t init;
    ConfigBuilder bad;
    ConfigBuilder good;

    bad.Set<std::string>( "timeSource", "gps" );
    init.config = bad.Dump();
    init.callback = collector.Callback();
    EXPECT_NE( QC_STATUS_OK, node.Initialize( init ) );
    EXPECT_EQ( QC_OBJECT_STATE_INITIAL, node.GetState() );
    EXPECT_EQ( 0, sensor->openCount ) << "the sensor must not be touched";

    init.config = good.Dump();
    EXPECT_EQ( QC_STATUS_OK, node.Initialize( init ) );
    EXPECT_EQ( QC_OBJECT_STATE_READY, node.GetState() );
    EXPECT_EQ( QC_STATUS_OK, node.DeInitialize() );
}

// ---------------------------------------------------------------------------
// Lifecycle ordering
//
// The Graph Framework drives Initialize() -> Start() -> ProcessFrameDescriptor() -> Stop() ->
// DeInitialize(). These cases assert the node rejects calls made out of that order.
// ---------------------------------------------------------------------------

/**
 * @brief Every call but Initialize() before Initialize()
 * @expected QC_STATUS_BAD_STATE, the state stays initial
 */
TEST( NodeImuStateMachine, CallsBeforeInitialize )
{
    ScopedMockSensor sensor;
    Imu node;
    NodeFrameDescriptorFlat<1> frameDesc;
    ImuDescriptor_t imu;
    (void) frameDesc.SetBuffer( 0, imu );

    EXPECT_EQ( QC_OBJECT_STATE_INITIAL, node.GetState() );
    EXPECT_EQ( QC_STATUS_BAD_STATE, node.Start() );
    EXPECT_EQ( QC_STATUS_BAD_STATE, node.Stop() );
    EXPECT_EQ( QC_STATUS_BAD_STATE, node.DeInitialize() );
    EXPECT_EQ( QC_STATUS_BAD_STATE, node.ProcessFrameDescriptor( frameDesc ) );
    EXPECT_EQ( QC_OBJECT_STATE_INITIAL, node.GetState() );
}

/**
 * @brief Initialize() twice, Start() twice, Stop() and DeInitialize() in the wrong states
 * @expected QC_STATUS_BAD_STATE
 */
TEST( NodeImuStateMachine, CallsInTheWrongState )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;
    QCNodeInit_t init;

    init.config = config.Dump();
    init.callback = collector.Callback();
    ASSERT_EQ( QC_STATUS_OK, node.Initialize( init ) );
    EXPECT_EQ( QC_STATUS_BAD_STATE, node.Initialize( init ) ) << "initialized twice";
    EXPECT_EQ( 1, sensor->openCount ) << "the second Initialize() must not open the sensor again";
    EXPECT_EQ( QC_STATUS_BAD_STATE, node.Stop() ) << "stopped while ready";

    ASSERT_EQ( QC_STATUS_OK, node.Start() );
    EXPECT_EQ( QC_STATUS_BAD_STATE, node.Start() ) << "started twice";
    EXPECT_EQ( 1, sensor->startCount );
    EXPECT_EQ( QC_STATUS_BAD_STATE, node.DeInitialize() ) << "deinitialized while running";
    EXPECT_EQ( QC_OBJECT_STATE_RUNNING, node.GetState() );

    ASSERT_EQ( QC_STATUS_OK, node.Stop() );
    EXPECT_EQ( QC_STATUS_BAD_STATE, node.Stop() ) << "stopped twice";
    ASSERT_EQ( QC_STATUS_OK, node.DeInitialize() );
    EXPECT_EQ( QC_STATUS_BAD_STATE, node.Start() ) << "started after DeInitialize()";
}

/**
 * @brief Start, Stop, Start, Stop and DeInitialize, Initialize again, with samples each time
 * @coverage ImuImpl.cpp, restarting of the sensor and of the delivery thread
 */
TEST( NodeImuStateMachine, Restart )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;

    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    ASSERT_TRUE( collector.WaitForSamples( 1 ) );
    ASSERT_EQ( QC_STATUS_OK, node.Stop() );

    ASSERT_EQ( QC_STATUS_OK, node.Start() );
    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    ASSERT_TRUE( collector.WaitForSamples( 2 ) );
    ASSERT_EQ( QC_STATUS_OK, node.Stop() );
    EXPECT_EQ( 2, sensor->startCount );
    EXPECT_EQ( 2, sensor->stopCount );

    // The sample number counts from each Start().
    std::vector<ImuDescriptor_t> samples = collector.Samples();
    ASSERT_EQ( 2u, samples.size() );
    EXPECT_EQ( 0u, samples[0].id );
    EXPECT_EQ( 0u, samples[1].id );

    ASSERT_EQ( QC_STATUS_OK, node.DeInitialize() );
    EXPECT_EQ( 1, sensor->closeCount );

    QCNodeInit_t init;
    init.config = config.Dump();
    init.callback = collector.Callback();
    ASSERT_EQ( QC_STATUS_OK, node.Initialize( init ) );
    ASSERT_EQ( QC_STATUS_OK, node.Start() );
    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    ASSERT_TRUE( collector.WaitForSamples( 3 ) );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );
    EXPECT_EQ( 2, sensor->openCount );
}

/**
 * @brief No callback, or buffers, in the initialization
 * @expected QC_STATUS_BAD_ARGUMENTS, the sensor is not opened
 */
TEST( NodeImuStateMachine, InitializeArguments )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;
    QCNodeInit_t init;
    BufferDescriptor_t buffer;

    init.config = config.Dump();
    EXPECT_EQ( QC_STATUS_BAD_ARGUMENTS, node.Initialize( init ) ) << "no callback";

    init.callback = collector.Callback();
    init.buffers.push_back( buffer );
    EXPECT_EQ( QC_STATUS_BAD_ARGUMENTS, node.Initialize( init ) ) << "a buffer";

    EXPECT_EQ( QC_OBJECT_STATE_INITIAL, node.GetState() );
    EXPECT_EQ( 0, sensor->openCount );

    init.buffers.clear();
    EXPECT_EQ( QC_STATUS_OK, node.Initialize( init ) );
    EXPECT_EQ( QC_STATUS_OK, node.DeInitialize() );
}

/**
 * @brief The sensor cannot be opened
 * @expected QC_STATUS_FAIL from Initialize(), the sensor is closed, and Initialize() can be tried
 * again
 */
TEST( NodeImuStateMachine, SensorNotFound )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;
    QCNodeInit_t init;

    sensor->openStatus = QC_STATUS_FAIL;
    init.config = config.Dump();
    init.callback = collector.Callback();
    EXPECT_EQ( QC_STATUS_FAIL, node.Initialize( init ) );
    EXPECT_EQ( QC_OBJECT_STATE_INITIAL, node.GetState() );
    EXPECT_EQ( 1, sensor->openCount );
    EXPECT_EQ( 1, sensor->closeCount ) << "the sensor interface must be closed";
    EXPECT_EQ( QC_STATUS_BAD_STATE, node.Start() );

    sensor->openStatus = QC_STATUS_OK;
    EXPECT_EQ( QC_STATUS_OK, node.Initialize( init ) );
    EXPECT_EQ( QC_OBJECT_STATE_READY, node.GetState() );
    EXPECT_EQ( QC_STATUS_OK, node.DeInitialize() );
}

/**
 * @brief The sensor cannot start measuring
 * @expected QC_STATUS_FAIL from Start(), the node stays ready, and Start() can be tried again
 */
TEST( NodeImuStateMachine, SensorFailsToStart )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;
    QCNodeInit_t init;

    init.config = config.Dump();
    init.callback = collector.Callback();
    ASSERT_EQ( QC_STATUS_OK, node.Initialize( init ) );

    sensor->startStatus = QC_STATUS_FAIL;
    EXPECT_EQ( QC_STATUS_FAIL, node.Start() );
    EXPECT_EQ( QC_OBJECT_STATE_READY, node.GetState() );
    EXPECT_FALSE( sensor->EmitPacket( FullPacket() ) );
    EXPECT_EQ( 0u, collector.Count() );
    EXPECT_EQ( QC_STATUS_BAD_STATE, node.Stop() );

    sensor->startStatus = QC_STATUS_OK;
    ASSERT_EQ( QC_STATUS_OK, node.Start() );
    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    EXPECT_TRUE( collector.WaitForSamples( 1 ) );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );
}

/**
 * @brief The sensor does not confirm that it stopped measuring
 * @expected QC_STATUS_FAIL from Stop(), no callback after it, the node is ready and starts again
 */
TEST( NodeImuStateMachine, SensorDoesNotConfirmStop )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;

    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    ASSERT_TRUE( collector.WaitForSamples( 1 ) );

    sensor->stopStatus = QC_STATUS_FAIL;
    EXPECT_EQ( QC_STATUS_FAIL, node.Stop() );
    EXPECT_EQ( QC_OBJECT_STATE_READY, node.GetState() );
    const size_t delivered = collector.Count();
    sensor->EmitStalePacket( FullPacket() );
    std::this_thread::sleep_for( std::chrono::milliseconds( 50 ) );
    EXPECT_EQ( delivered, collector.Count() );

    sensor->stopStatus = QC_STATUS_OK;
    ASSERT_EQ( QC_STATUS_OK, node.Start() );
    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    EXPECT_TRUE( collector.WaitForSamples( delivered + 1 ) );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );
}

/**
 * @brief The sensor interface answers the opening with QC_STATUS_BAD_STATE
 * @expected The node is not initialized, as for any other failure, and the sensor interface of the
 * node is closed: the status is the sensor's, it does not mean the node was in a wrong state
 * @coverage ImuImpl.cpp, Initialize: the cleanup of a failed opening
 */
TEST( NodeImuStateMachine, SensorInterfaceAnswersBadState )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;
    QCNodeInit_t init;

    sensor->openStatus = QC_STATUS_BAD_STATE;
    init.config = config.Dump();
    init.callback = collector.Callback();
    EXPECT_EQ( QC_STATUS_BAD_STATE, node.Initialize( init ) );
    EXPECT_EQ( QC_OBJECT_STATE_INITIAL, node.GetState() );
    EXPECT_EQ( 1, sensor->closeCount );

    sensor->openStatus = QC_STATUS_OK;
    EXPECT_EQ( QC_STATUS_OK, node.Initialize( init ) );
    EXPECT_EQ( QC_STATUS_OK, node.DeInitialize() );
}

/**
 * @brief Stop() called from the callback, which runs on the thread Stop() waits for
 * @expected QC_STATUS_BAD_STATE from the callback instead of a deadlock; Stop() from outside works
 */
TEST( NodeImuStateMachine, StopFromTheCallback )
{
    ScopedMockSensor sensor;
    Imu node;
    ConfigBuilder config;
    QCNodeInit_t init;
    std::mutex lock;
    std::condition_variable cv;
    bool bCalled = false;
    QCStatus_e stopStatus = QC_STATUS_OK;
    QCStatus_e deinitStatus = QC_STATUS_OK;

    init.config = config.Dump();
    init.callback = [&]( const QCNodeEventInfo_t & ) {
        const QCStatus_e stop = node.Stop();
        const QCStatus_e deinit = node.DeInitialize();
        {
            std::lock_guard<std::mutex> guard( lock );
            stopStatus = stop;
            deinitStatus = deinit;
            bCalled = true;
        }
        cv.notify_all();
    };

    ASSERT_EQ( QC_STATUS_OK, node.Initialize( init ) );
    ASSERT_EQ( QC_STATUS_OK, node.Start() );
    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    {
        std::unique_lock<std::mutex> guard( lock );
        ASSERT_TRUE( cv.wait_for( guard, std::chrono::milliseconds( kWaitMs ),
                                  [&]() { return bCalled; } ) );
    }
    EXPECT_EQ( QC_STATUS_BAD_STATE, stopStatus );
    EXPECT_EQ( QC_STATUS_BAD_STATE, deinitStatus );
    EXPECT_EQ( QC_OBJECT_STATE_RUNNING, node.GetState() );

    ASSERT_EQ( QC_STATUS_OK, node.Stop() );
    ASSERT_EQ( QC_STATUS_OK, node.DeInitialize() );
}

/**
 * @brief The node destroyed while it runs
 * @coverage ImuImpl.cpp, destructor: the sensor is stopped and closed, the thread is joined
 */
TEST( NodeImuStateMachine, DestroyedWhileRunning )
{
    ScopedMockSensor sensor;
    Collector collector;
    ConfigBuilder config;

    {
        Imu node;
        ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
        ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
        ASSERT_TRUE( collector.WaitForSamples( 1 ) );
    }

    EXPECT_EQ( 1, sensor->stopCount );
    EXPECT_EQ( 1, sensor->closeCount );
    EXPECT_FALSE( sensor->EmitPacket( FullPacket() ) );
}

// ---------------------------------------------------------------------------
// Behaviour against the packets of a sensor
// ---------------------------------------------------------------------------

/**
 * @brief The node is created by the factory, with the node type of the IMU
 * @coverage Imu.cpp, registration with QCNodeFactory
 */
TEST( NodeImu, FactoryCreatesTheNode )
{
    std::unique_ptr<QCNodeIfs> node;

    ASSERT_EQ( QC_STATUS_OK, QCNodeFactory::CreateNode( QC_NODE_TYPE_IMU, node ) );
    ASSERT_NE( nullptr, node );
    EXPECT_NE( nullptr, dynamic_cast<Imu *>( node.get() ) );
    EXPECT_EQ( QC_OBJECT_STATE_INITIAL, node->GetState() );
}

/**
 * @brief The configuration reaches the sensor
 * @coverage ImuImpl.cpp, OpenSensor
 */
TEST( NodeImu, OpensTheSensorWithTheConfiguration )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;

    config.Set<std::string>( "port", "/dev/ttyUSB3" )
            .Set<uint32_t>( "baudrate", 460800 )
            .Set<std::string>( "deviceId", "00800210C2" )
            .Set<bool>( "configureDevice", true )
            .Set<uint32_t>( "outputDataRate", 200 );
    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );

    EXPECT_EQ( "/dev/ttyUSB3", sensor->openParams.port );
    EXPECT_EQ( 460800u, sensor->openParams.baudrate );
    EXPECT_EQ( "00800210C2", sensor->openParams.deviceId );
    EXPECT_TRUE( sensor->openParams.configureOutput );
    EXPECT_EQ( 200u, sensor->openParams.outputDataRate );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );
}

/**
 * @brief The defaults reach the sensor: scan all the ports, and do not configure it
 * @coverage ImuImpl.cpp, OpenSensor
 */
TEST( NodeImu, ScansAndDoesNotConfigureByDefault )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;

    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    EXPECT_EQ( "", sensor->openParams.port );
    EXPECT_EQ( 0u, sensor->openParams.baudrate );
    EXPECT_EQ( "", sensor->openParams.deviceId );
    EXPECT_FALSE( sensor->openParams.configureOutput );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );
}

/**
 * @brief A packet with the three estimates becomes one ImuDescriptor_t at index 0
 * @coverage ImuImpl.cpp, Fill and Deliver: values, covariances, frame id, event info
 */
TEST( NodeImu, DeliversTheSample )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;

    config.Set<std::string>( "frameId", "imu_front" )
            .SetArray( "orientationStddev", { 0.1, 0.2, 0.3 } )
            .SetArray( "angularVelocityStddev", { 0.01, 0.02, 0.03 } )
            .SetArray( "linearAccelerationStddev", { 0.4, 0.5, 0.6 } );
    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    ASSERT_TRUE( collector.WaitForSamples( 1 ) );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );

    EXPECT_EQ( QC_STATUS_OK, collector.firstStatus );
    EXPECT_EQ( QC_OBJECT_STATE_RUNNING, collector.firstState );
    EXPECT_EQ( "imu0", collector.firstNode.name );
    EXPECT_EQ( QC_NODE_TYPE_IMU, collector.firstNode.type );
    EXPECT_EQ( 0u, collector.unexpected );

    const std::vector<ImuDescriptor_t> samples = collector.Samples();
    ASSERT_EQ( 1u, samples.size() );
    const ImuDescriptor_t &imu = samples[0];

    EXPECT_STREQ( "imu_front", imu.frameId.CStr() );
    EXPECT_EQ( 0u, imu.id );

    EXPECT_DOUBLE_EQ( 0.1, imu.orientation.x );
    EXPECT_DOUBLE_EQ( 0.2, imu.orientation.y );
    EXPECT_DOUBLE_EQ( 0.3, imu.orientation.z );
    EXPECT_DOUBLE_EQ( 0.9, imu.orientation.w );
    EXPECT_DOUBLE_EQ( 0.01, imu.angular_velocity.x );
    EXPECT_DOUBLE_EQ( -0.02, imu.angular_velocity.y );
    EXPECT_DOUBLE_EQ( 0.03, imu.angular_velocity.z );
    EXPECT_DOUBLE_EQ( 0.5, imu.linear_acceleration.x );
    EXPECT_DOUBLE_EQ( -0.25, imu.linear_acceleration.y );
    EXPECT_DOUBLE_EQ( 9.81, imu.linear_acceleration.z );

    // The covariance is the variance on the diagonal, row-major.
    const double orientationCov[9] = { 0.01, 0, 0, 0, 0.04, 0, 0, 0, 0.09 };
    const double angularCov[9] = { 0.0001, 0, 0, 0, 0.0004, 0, 0, 0, 0.0009 };
    const double accelCov[9] = { 0.16, 0, 0, 0, 0.25, 0, 0, 0, 0.36 };
    for ( int i = 0; i < 9; i++ )
    {
        EXPECT_NEAR( orientationCov[i], imu.orientation_covariance[i], 1e-12 ) << i;
        EXPECT_NEAR( angularCov[i], imu.angular_velocity_covariance[i], 1e-12 ) << i;
        EXPECT_NEAR( accelCov[i], imu.linear_acceleration_covariance[i], 1e-12 ) << i;
    }
}

/**
 * @brief The standard deviations are zero by default: a known estimate with a zero covariance
 * @coverage ImuImpl.cpp, Fill
 */
TEST( NodeImu, ZeroCovarianceByDefault )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;

    ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor, { FullPacket() }, samples ) );
    for ( int i = 0; i < 9; i++ )
    {
        EXPECT_EQ( 0.0, samples[0].orientation_covariance[i] ) << i;
        EXPECT_EQ( 0.0, samples[0].angular_velocity_covariance[i] ) << i;
        EXPECT_EQ( 0.0, samples[0].linear_acceleration_covariance[i] ) << i;
    }
    EXPECT_STREQ( "imu_link", samples[0].frameId.CStr() );
}

/**
 * @brief The packet of an IMU, which has no filter: no orientation
 * @coverage ImuImpl.cpp, Fill: the orientation is unknown, as sensor_msgs/Imu defines it
 */
TEST( NodeImu, SensorWithoutOrientation )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;

    config.SetArray( "orientationStddev", { 0.1, 0.1, 0.1 } );
    ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor, { ImuOnlyPacket() }, samples ) );
    const ImuDescriptor_t &imu = samples[0];

    EXPECT_EQ( 0.0, imu.orientation.x );
    EXPECT_EQ( 0.0, imu.orientation.y );
    EXPECT_EQ( 0.0, imu.orientation.z );
    EXPECT_EQ( 1.0, imu.orientation.w ) << "the identity";
    EXPECT_EQ( -1.0, imu.orientation_covariance[0] );
    for ( int i = 1; i < 9; i++ )
    {
        EXPECT_EQ( 0.0, imu.orientation_covariance[i] ) << i;
    }
    EXPECT_DOUBLE_EQ( 0.01, imu.angular_velocity.x );
    EXPECT_DOUBLE_EQ( 9.81, imu.linear_acceleration.z );
}

/**
 * @brief Packets with only some of the estimates: the others are unknown, and zero
 * @coverage ImuImpl.cpp, Fill: each estimate is independent
 */
TEST( NodeImu, PartialPackets )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;
    XsensPacket_t gyroOnly = ImuOnlyPacket();
    gyroOnly.hasLinearAcceleration = false;
    XsensPacket_t accelOnly = ImuOnlyPacket();
    accelOnly.hasAngularVelocity = false;

    config.SetArray( "angularVelocityStddev", { 0.1, 0.1, 0.1 } )
            .SetArray( "linearAccelerationStddev", { 0.2, 0.2, 0.2 } );
    ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor, { gyroOnly, accelOnly }, samples ) );

    EXPECT_NEAR( 0.01, samples[0].angular_velocity_covariance[0], 1e-12 );
    EXPECT_DOUBLE_EQ( 0.01, samples[0].angular_velocity.x );
    EXPECT_EQ( -1.0, samples[0].linear_acceleration_covariance[0] );
    EXPECT_EQ( 0.0, samples[0].linear_acceleration.x );
    EXPECT_EQ( 0.0, samples[0].linear_acceleration.z );

    EXPECT_EQ( -1.0, samples[1].angular_velocity_covariance[0] );
    EXPECT_EQ( 0.0, samples[1].angular_velocity.x );
    EXPECT_NEAR( 0.04, samples[1].linear_acceleration_covariance[0], 1e-12 );
    EXPECT_DOUBLE_EQ( 9.81, samples[1].linear_acceleration.z );
}

/**
 * @brief A packet without any estimate, e.g. only a status, is not a sample
 * @coverage ImuImpl.cpp, OnPacket: it is not delivered, and does not take a sample number
 */
TEST( NodeImu, PacketWithoutEstimatesIsNotASample )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;
    XsensPacket_t empty;

    empty.hasUtcTime = true;
    empty.utcTimeNs = 42;
    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    ASSERT_TRUE( sensor->EmitPacket( empty ) );
    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    ASSERT_TRUE( collector.WaitForSamples( 1 ) );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );

    const std::vector<ImuDescriptor_t> samples = collector.Samples();
    ASSERT_EQ( 1u, samples.size() );
    EXPECT_EQ( 0u, samples[0].id );
    EXPECT_EQ( 1u, Monitor( node ).sampleCount );
}

/**
 * @brief The samples are delivered in the order of the sensor, numbered from 0
 * @coverage ImuImpl.cpp, delivery thread; sample numbers
 */
TEST( NodeImu, SamplesAreNumberedInOrder )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;
    std::vector<XsensPacket_t> packets;

    for ( int i = 0; i < 20; i++ )
    {
        XsensPacket_t packet = FullPacket();
        packet.linearAcceleration[0] = static_cast<double>( i );
        packets.push_back( packet );
    }
    ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor, packets, samples ) );
    for ( size_t i = 0; i < samples.size(); i++ )
    {
        EXPECT_EQ( i, samples[i].id );
        EXPECT_DOUBLE_EQ( static_cast<double>( i ), samples[i].linear_acceleration.x );
    }
}

/**
 * @brief A sensor that numbers its packets: the id is its packet counter, over the 16-bit wrap
 * @coverage ImuImpl.cpp, NumberOf
 */
TEST( NodeImu, SamplesAreNumberedByThePacketCounter )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;

    ASSERT_NO_FATAL_FAILURE(
            RunNode( config, sensor,
                     { CountedPacket( 65533 ), CountedPacket( 65534 ), CountedPacket( 65535 ),
                       CountedPacket( 0 ), CountedPacket( 1 ) },
                     samples ) );
    for ( size_t i = 0; i < samples.size(); i++ )
    {
        EXPECT_EQ( 65533u + i, samples[i].id ) << i;
    }
}

/**
 * @brief Packets the sensor numbered that never reached the node
 * @coverage ImuImpl.cpp, NumberOf: the gaps of the packet counter, counted in lostCount
 */
TEST( NodeImu, LostSamplesAreCounted )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;

    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    const uint16_t counters[] = { 10, 11, 14, 15, 20 };
    for ( uint16_t counter : counters )
    {
        ASSERT_TRUE( sensor->EmitPacket( CountedPacket( counter ) ) );
    }
    ASSERT_TRUE( collector.WaitForSamples( 5 ) );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );

    // 12 and 13, then 16 to 19, are not there: the ids show the gaps.
    const uint64_t expected[5] = { 10, 11, 14, 15, 20 };
    const std::vector<ImuDescriptor_t> samples = collector.Samples();
    ASSERT_EQ( 5u, samples.size() );
    for ( size_t i = 0; i < 5u; i++ )
    {
        EXPECT_EQ( expected[i], samples[i].id ) << i;
    }
    EXPECT_EQ( 6u, Monitor( node ).lostCount );
    EXPECT_EQ( 0u, Monitor( node ).dropCount );
}

/**
 * @brief A packet that is not a sample is numbered all the same: it is not a loss
 * @coverage ImuImpl.cpp, OnPacket: the counter of every packet is followed
 */
TEST( NodeImu, PacketsWithoutEstimatesAreNoLosses )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;
    XsensPacket_t status = CountedPacket( 2 );

    status.hasOrientation = false;
    status.hasAngularVelocity = false;
    status.hasLinearAcceleration = false;
    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    ASSERT_TRUE( sensor->EmitPacket( CountedPacket( 1 ) ) );
    ASSERT_TRUE( sensor->EmitPacket( status ) );
    ASSERT_TRUE( sensor->EmitPacket( CountedPacket( 3 ) ) );
    ASSERT_TRUE( collector.WaitForSamples( 2 ) );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );

    const std::vector<ImuDescriptor_t> samples = collector.Samples();
    ASSERT_EQ( 2u, samples.size() );
    EXPECT_EQ( 1u, samples[0].id );
    EXPECT_EQ( 3u, samples[1].id );
    EXPECT_EQ( 0u, Monitor( node ).lostCount );
}

/**
 * @brief The queue drops samples of a sensor that numbers them: the ids show it, nothing is lost
 * @coverage ImuImpl.cpp, OnPacket: drop count and lost count are apart
 */
TEST( NodeImu, DroppedSamplesAreNotLostSamples )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;

    config.Set<uint32_t>( "queueSize", 2 );
    collector.Close();   // the callback blocks after the first sample
    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    ASSERT_TRUE( sensor->EmitPacket( CountedPacket( 100 ) ) );
    ASSERT_TRUE( collector.WaitForSamples( 1 ) );
    for ( uint16_t counter = 101; counter <= 105; counter++ )
    {
        ASSERT_TRUE( sensor->EmitPacket( CountedPacket( counter ) ) );
    }
    collector.Open();
    ASSERT_TRUE( collector.WaitForSamples( 3 ) );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );

    const std::vector<ImuDescriptor_t> samples = collector.Samples();
    ASSERT_EQ( 3u, samples.size() );
    EXPECT_EQ( 100u, samples[0].id );
    EXPECT_EQ( 104u, samples[1].id );
    EXPECT_EQ( 105u, samples[2].id );
    EXPECT_EQ( 3u, Monitor( node ).dropCount );
    EXPECT_EQ( 0u, Monitor( node ).lostCount );
}

/**
 * @brief time_option 0: the UTC time of the sensor, as it is
 * @coverage ImuImpl.cpp, StampNs: timeSource mti_utc, CLOCK_REALTIME
 */
TEST( NodeImu, StampWithTheUtcTimeOfTheSensor )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;
    XsensPacket_t first = FullPacket();
    XsensPacket_t second = FullPacket();

    first.utcTimeNs = 1700000000123456789ULL;
    second.utcTimeNs = first.utcTimeNs + 10 * kNsPerMs;
    ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor, { first, second }, samples ) );

    EXPECT_EQ( first.utcTimeNs, samples[0].timestampNs );
    EXPECT_EQ( second.utcTimeNs, samples[1].timestampNs );
}

/**
 * @brief The UTC time on the monotonic clock: the offset between the clocks is applied
 * @coverage ImuImpl.cpp, StampNs: clock monotonic
 */
TEST( NodeImu, StampWithTheUtcTimeOnTheMonotonicClock )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;
    XsensPacket_t packet = FullPacket();

    config.Set<std::string>( "clock", "monotonic" );
    // The sensor reports the current UTC time: one before the boot of the host has no monotonic
    // time, and is delivered as 0.
    const int64_t offset = ClockNs( CLOCK_MONOTONIC ) - ClockNs( CLOCK_REALTIME );
    packet.utcTimeNs = static_cast<uint64_t>( ClockNs( CLOCK_REALTIME ) );
    ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor, { packet }, samples ) );

    const int64_t shift = static_cast<int64_t>( samples[0].timestampNs ) -
                          static_cast<int64_t>( packet.utcTimeNs );
    EXPECT_LT( std::abs( shift - offset ), 50 * kNsPerMs );
}

/**
 * @brief A UTC time that has no monotonic time, as it is before the boot of the host
 * @coverage ImuImpl.cpp, StampNs: a negative time is delivered as 0
 */
TEST( NodeImu, UtcTimeBeforeBootOnTheMonotonicClock )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;
    XsensPacket_t packet = FullPacket();

    config.Set<std::string>( "clock", "monotonic" );
    packet.utcTimeNs = 1000000000ULL;   // 1970
    ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor, { packet }, samples ) );
    EXPECT_EQ( 0u, samples[0].timestampNs );
}

/**
 * @brief time_option 0 without a valid UTC time: the sample time of the sensor
 * @coverage ImuImpl.cpp, StampNs and SampleTimeNs: fallback, steps of 100 us, a late packet
 */
TEST( NodeImu, UtcTimeFallsBackToTheSampleTime )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;
    const int64_t before = ClockNs( CLOCK_REALTIME );

    // 100 ticks of 100 us forward, 50 back (a late packet), 150 forward.
    ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor,
                                      { SampleTimePacket( 5000 ), SampleTimePacket( 5100 ),
                                        SampleTimePacket( 5050 ), SampleTimePacket( 5200 ) },
                                      samples ) );
    const int64_t after = ClockNs( CLOCK_REALTIME );

    // The first sample has the host time, the others follow the counter.
    const int64_t first = static_cast<int64_t>( samples[0].timestampNs );
    EXPECT_GE( first, before );
    EXPECT_LE( first, after );
    EXPECT_EQ( first + 10 * kNsPerMs, static_cast<int64_t>( samples[1].timestampNs ) );
    EXPECT_EQ( first + 5 * kNsPerMs, static_cast<int64_t>( samples[2].timestampNs ) );
    EXPECT_EQ( first + 20 * kNsPerMs, static_cast<int64_t>( samples[3].timestampNs ) );
}

/**
 * @brief time_option 1: the sample time of the sensor, though the UTC time is there
 * @coverage ImuImpl.cpp, StampNs: timeSource mti_sample_time ignores the UTC time
 */
TEST( NodeImu, StampWithTheSampleTimeOfTheSensor )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;
    XsensPacket_t first = FullPacket();
    XsensPacket_t second = FullPacket();
    const int64_t before = ClockNs( CLOCK_REALTIME );

    config.Set<std::string>( "timeSource", "mti_sample_time" );
    first.sampleTime = 70000;
    second.sampleTime = 70250;
    ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor, { first, second }, samples ) );
    const int64_t after = ClockNs( CLOCK_REALTIME );

    const int64_t stamp0 = static_cast<int64_t>( samples[0].timestampNs );
    EXPECT_GE( stamp0, before );
    EXPECT_LE( stamp0, after ) << "the UTC time of the packet must not be used";
    EXPECT_EQ( stamp0 + 25 * kNsPerMs, static_cast<int64_t>( samples[1].timestampNs ) );
}

/**
 * @brief A sensor whose UTC time becomes valid while it runs, as a GNSS sensor gets its fix
 * @coverage ImuImpl.cpp, StampNs: the time base is decided with the first sample of the run
 *
 * The UTC time of the sensor is 1000 s ahead of the host here. Stamped with it from the sample it
 * appears with, the samples would step forward by 1000 s, and back by as much on a sensor that
 * loses its fix: the samples keep to the sample time from the host time of the first one.
 */
TEST( NodeImu, TimeBaseDoesNotChangeWhenTheUtcTimeAppears )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;
    std::vector<XsensPacket_t> packets;
    const int64_t before = ClockNs( CLOCK_REALTIME );

    for ( int i = 0; i < 6; i++ )
    {
        XsensPacket_t packet = SampleTimePacket( 20000 + 100 * static_cast<uint64_t>( i ) );
        packet.hasUtcTime = ( i >= 3 );   // the fix comes with the 4th sample
        packet.utcTimeNs = static_cast<uint64_t>( before + 1000 * 1000000000LL );
        packets.push_back( packet );
    }
    ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor, packets, samples ) );
    const int64_t after = ClockNs( CLOCK_REALTIME );

    const int64_t first = static_cast<int64_t>( samples[0].timestampNs );
    EXPECT_GE( first, before );
    EXPECT_LE( first, after );
    for ( size_t i = 0; i < samples.size(); i++ )
    {
        EXPECT_EQ( first + static_cast<int64_t>( i ) * 10 * kNsPerMs,
                   static_cast<int64_t>( samples[i].timestampNs ) )
                << i;
    }
}

/**
 * @brief The UTC time comes with some of the packets only, e.g. every 5th
 * @coverage ImuImpl.cpp, UtcBaseNs: the others follow the sample time from the last UTC time
 *
 * The UTC time of the sensor is 1000 s ahead of the host here: a packet stamped with the host time
 * would step by 1000 s. All of them are on the UTC time, in steps of 10 ms, like the sensor.
 */
TEST( NodeImu, PacketsWithoutUtcTimeFollowTheSampleTime )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;
    std::vector<XsensPacket_t> packets;
    const int64_t base = ClockNs( CLOCK_REALTIME ) + 1000 * 1000000000LL;

    for ( int i = 0; i < 15; i++ )
    {
        XsensPacket_t packet = SampleTimePacket( 30000 + 100 * static_cast<uint64_t>( i ) );
        packet.hasUtcTime = ( 0 == ( i % 5 ) );
        packet.utcTimeNs = static_cast<uint64_t>( base + i * 10 * kNsPerMs );
        packets.push_back( packet );
    }
    ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor, packets, samples ) );

    for ( size_t i = 0; i < samples.size(); i++ )
    {
        EXPECT_EQ( base + static_cast<int64_t>( i ) * 10 * kNsPerMs,
                   static_cast<int64_t>( samples[i].timestampNs ) )
                << i;
    }
}

/**
 * @brief A sensor with a UTC time but no sample time: the UTC time, and the host time where it is
 * missing
 * @coverage ImuImpl.cpp, UtcBaseNs: nothing to follow
 */
TEST( NodeImu, UtcTimeWithoutSampleTime )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;
    std::vector<XsensPacket_t> packets;
    const int64_t base = ClockNs( CLOCK_REALTIME ) + 1000 * 1000000000LL;

    for ( int i = 0; i < 4; i++ )
    {
        XsensPacket_t packet = ImuOnlyPacket();
        packet.hasSampleTime = false;
        packet.hasUtcTime = ( i < 3 );
        packet.utcTimeNs = static_cast<uint64_t>( base + i * 10 * kNsPerMs );
        packets.push_back( packet );
    }
    const int64_t before = ClockNs( CLOCK_REALTIME );
    ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor, packets, samples ) );
    const int64_t after = ClockNs( CLOCK_REALTIME );

    for ( size_t i = 0; i < 3u; i++ )
    {
        EXPECT_EQ( base + static_cast<int64_t>( i ) * 10 * kNsPerMs,
                   static_cast<int64_t>( samples[i].timestampNs ) )
                << i;
    }
    EXPECT_GE( static_cast<int64_t>( samples[3].timestampNs ), before - 1000000000LL );
    EXPECT_LE( static_cast<int64_t>( samples[3].timestampNs ), after );
}

/**
 * @brief time_option 2: the host time of each packet, whatever the sensor says
 * @coverage ImuImpl.cpp, StampNs: timeSource host
 */
TEST( NodeImu, StampWithTheHostTime )
{
    ScopedMockSensor sensor;
    ConfigBuilder config;
    std::vector<ImuDescriptor_t> samples;
    XsensPacket_t first = FullPacket();
    XsensPacket_t second = FullPacket();
    const int64_t before = ClockNs( CLOCK_REALTIME );

    config.Set<std::string>( "timeSource", "host" );
    first.utcTimeNs = 12345;
    second.sampleTime = first.sampleTime + 1000000;
    ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor, { first, second }, samples ) );
    const int64_t after = ClockNs( CLOCK_REALTIME );

    for ( const ImuDescriptor_t &imu : samples )
    {
        EXPECT_GE( static_cast<int64_t>( imu.timestampNs ), before );
        EXPECT_LE( static_cast<int64_t>( imu.timestampNs ), after );
    }
}

/**
 * @brief No time in the packet at all: the host time, on the clock asked for
 * @coverage ImuImpl.cpp, StampNs: the last fallback; CLOCK_MONOTONIC
 */
TEST( NodeImu, StampWithoutAnyTimeInThePacket )
{
    XsensPacket_t packet = ImuOnlyPacket();
    packet.hasUtcTime = false;
    packet.hasSampleTime = false;

    for ( const char *clock : { "realtime", "monotonic" } )
    {
        ScopedMockSensor sensor;
        ConfigBuilder config;
        std::vector<ImuDescriptor_t> samples;
        const clockid_t id =
                ( std::string( "realtime" ) == clock ) ? CLOCK_REALTIME : CLOCK_MONOTONIC;

        config.Set<std::string>( "clock", clock );
        const int64_t before = ClockNs( id );
        ASSERT_NO_FATAL_FAILURE( RunNode( config, sensor, { packet }, samples ) ) << clock;
        const int64_t after = ClockNs( id );

        EXPECT_GE( static_cast<int64_t>( samples[0].timestampNs ), before ) << clock;
        EXPECT_LE( static_cast<int64_t>( samples[0].timestampNs ), after ) << clock;
    }
}

/**
 * @brief The callback is slower than the sensor: the queue drops the oldest samples
 * @coverage ImuImpl.cpp, OnPacket: queue of queueSize, drop count, the sensor is not held back
 */
TEST( NodeImu, QueueOverflowDropsTheOldestSamples )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;

    config.Set<uint32_t>( "queueSize", 4 );
    collector.Close();   // the callback blocks after the first sample
    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );

    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    ASSERT_TRUE( collector.WaitForSamples( 1 ) );   // sample 0 is in the blocked callback

    // 10 more samples (1 to 10) while the callback is blocked: the sensor thread is not held back,
    // the queue keeps the 4 newest and drops the 6 oldest.
    for ( int i = 0; i < 10; i++ )
    {
        ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    }
    EXPECT_EQ( 6u, Monitor( node ).dropCount );

    collector.Open();
    ASSERT_TRUE( collector.WaitForSamples( 5 ) );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );

    const std::vector<ImuDescriptor_t> samples = collector.Samples();
    ASSERT_EQ( 5u, samples.size() );
    const uint64_t expectedIds[5] = { 0, 7, 8, 9, 10 };
    for ( size_t i = 0; i < 5; i++ )
    {
        EXPECT_EQ( expectedIds[i], samples[i].id ) << i;
    }
    EXPECT_EQ( 6u, Monitor( node ).dropCount );
    EXPECT_EQ( 5u, Monitor( node ).sampleCount );
}

/**
 * @brief Nothing is delivered after Stop() returned, though samples were queued behind a callback
 * that did not return, and a late packet of a sensor that breaks its contract is ignored
 * @coverage ImuImpl.cpp, StopStreaming: the delivery thread is joined, the packets are no longer
 * accepted
 */
TEST( NodeImu, NothingIsDeliveredAfterStop )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;

    collector.Close();
    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    ASSERT_TRUE( collector.WaitForSamples( 1 ) );
    for ( int i = 0; i < 5; i++ )
    {
        ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );   // queued behind the blocked callback
    }

    // Stop() waits for the callback in flight: let it go from another thread.
    std::thread opener( [&collector]() {
        std::this_thread::sleep_for( std::chrono::milliseconds( 100 ) );
        collector.Open();
    } );
    ASSERT_EQ( QC_STATUS_OK, node.Stop() );
    opener.join();

    // However many of the queued samples were delivered before the node went down, none is after
    // Stop() returned.
    const size_t delivered = collector.Count();
    EXPECT_GE( delivered, 1u );
    sensor->EmitStalePacket( FullPacket() );   // a sensor that breaks its contract
    std::this_thread::sleep_for( std::chrono::milliseconds( 100 ) );
    EXPECT_EQ( delivered, collector.Count() );
    EXPECT_EQ( QC_STATUS_OK, node.DeInitialize() );
}

/**
 * @brief No sample for periods of timeoutMs
 * @coverage ImuImpl.cpp, DeliveryMain: the timeout count
 *
 * Neither bound depends on how loaded the host is: the node waits for the periods, so it counts at
 * most one timeout for each period that went by, and at least 3 come in the end.
 */
TEST( NodeImu, CountsTheTimeouts )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;
    const int64_t timeoutMs = 40;

    config.Set<uint32_t>( "timeoutMs", static_cast<uint32_t>( timeoutMs ) );
    const auto start = std::chrono::steady_clock::now();
    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );

    const auto deadline = start + std::chrono::milliseconds( kWaitMs );
    while ( ( Monitor( node ).timeoutCount < 3u ) &&
            ( std::chrono::steady_clock::now() < deadline ) )
    {
        std::this_thread::sleep_for( std::chrono::milliseconds( 10 ) );
    }
    const ImuMonitor_t monitor = Monitor( node );
    const int64_t elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                      std::chrono::steady_clock::now() - start )
                                      .count();
    EXPECT_GE( monitor.timeoutCount, 3u );
    EXPECT_LE( static_cast<int64_t>( monitor.timeoutCount ), elapsedMs / timeoutMs );

    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    ASSERT_TRUE( collector.WaitForSamples( 1 ) );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );
    EXPECT_GE( Monitor( node ).timeoutCount, monitor.timeoutCount );
}

/**
 * @brief Samples that keep coming: no timeout
 * @coverage ImuImpl.cpp, DeliveryMain: the timeout is measured from the last sample
 *
 * A host that holds a thread back for a whole timeoutMs makes the node report a timeout, rightly.
 * The case allows one timeout for each period of timeoutMs in which no sample reached the callback,
 * so that it does not depend on the scheduler of a loaded machine: it is 0 on an idle one.
 */
TEST( NodeImu, NoTimeoutWhileSamplesArrive )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;
    const int64_t timeoutMs = 200;

    config.Set<uint32_t>( "timeoutMs", static_cast<uint32_t>( timeoutMs ) );
    const auto start = std::chrono::steady_clock::now();
    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    for ( int i = 0; i < 30; i++ )
    {
        ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
        std::this_thread::sleep_for( std::chrono::milliseconds( 10 ) );
    }
    ASSERT_TRUE( collector.WaitForSamples( 30 ) );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );
    const auto end = std::chrono::steady_clock::now();

    // A timeout needs a whole period without a sample: from the start to the first sample, between
    // two samples, or from the last sample to the stop.
    int64_t allowed = 0;
    auto previous = start;
    for ( const auto &arrival : collector.Arrivals() )
    {
        allowed += std::chrono::duration_cast<std::chrono::milliseconds>( arrival - previous )
                           .count() /
                   timeoutMs;
        previous = arrival;
    }
    allowed += std::chrono::duration_cast<std::chrono::milliseconds>( end - previous ).count() /
               timeoutMs;
    EXPECT_LE( static_cast<int64_t>( Monitor( node ).timeoutCount ), allowed );
}

/**
 * @brief Errors reported by the sensor are counted, and the node keeps delivering
 * @coverage ImuImpl.cpp, OnSensorError
 */
TEST( NodeImu, CountsTheSensorErrors )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;

    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    ASSERT_TRUE( sensor->EmitError( "XRV_DATAOVERFLOW" ) );
    ASSERT_TRUE( sensor->EmitError( "XRV_TIMEOUT" ) );
    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    ASSERT_TRUE( collector.WaitForSamples( 1 ) );
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );

    EXPECT_EQ( 2u, Monitor( node ).errorCount );
    EXPECT_EQ( 1u, Monitor( node ).sampleCount );
}

/**
 * @brief The monitoring: counters, the timestamp of the last sample, and the Place() contract
 * @coverage ImuMonitoring.cpp
 */
TEST( NodeImu, Monitoring )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;
    XsensPacket_t packet = FullPacket();
    ImuMonitor_t monitor{};
    uint32_t size = 0;

    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    QCNodeMonitoringIfs &ifs = node.GetMonitoringIfs();
    EXPECT_EQ( sizeof( ImuMonitor_t ), ifs.GetMaximalSize() );
    EXPECT_EQ( sizeof( ImuMonitor_t ), ifs.GetCurrentSize() );
    EXPECT_EQ( 0u, Monitor( node ).sampleCount );

    for ( int i = 0; i < 3; i++ )
    {
        packet.utcTimeNs = 1700000000000000000ULL + static_cast<uint64_t>( i );
        ASSERT_TRUE( sensor->EmitPacket( packet ) );
    }
    ASSERT_TRUE( collector.WaitForSamples( 3 ) );
    EXPECT_EQ( 3u, Monitor( node ).sampleCount );
    EXPECT_EQ( 1700000000000000002ULL, Monitor( node ).lastTimestampNs );
    EXPECT_EQ( 3u, static_cast<const ImuMonitor_t &>( ifs.Get() ).sampleCount );

    // A buffer that is too small gets the size, and nothing is written.
    size = sizeof( monitor ) - 1;
    EXPECT_EQ( QC_STATUS_OUT_OF_BOUND, ifs.Place( &monitor, size ) );
    EXPECT_EQ( sizeof( monitor ), size );
    EXPECT_EQ( 0u, monitor.sampleCount );
    size = sizeof( monitor );
    EXPECT_EQ( QC_STATUS_BAD_ARGUMENTS, ifs.Place( nullptr, size ) );

    // Initialize() starts the counters again.
    ASSERT_NO_FATAL_FAILURE( StopNode( node ) );
    QCNodeInit_t init;
    init.config = config.Dump();
    init.callback = collector.Callback();
    ASSERT_EQ( QC_STATUS_OK, node.Initialize( init ) );
    EXPECT_EQ( 0u, Monitor( node ).sampleCount );
    EXPECT_EQ( QC_STATUS_OK, node.DeInitialize() );
}

/**
 * @brief ProcessFrameDescriptor() accepts a delivered ImuDescriptor_t, which holds no buffer
 * @coverage ImuImpl.cpp, ReleaseFrame
 */
TEST( NodeImu, ProcessFrameDescriptor )
{
    ScopedMockSensor sensor;
    Imu node;
    Collector collector;
    ConfigBuilder config;
    ImuDescriptor_t imu;
    BufferDescriptor_t other;
    NodeFrameDescriptorFlat<1> imuFrame;
    NodeFrameDescriptorFlat<1> otherFrame;
    NodeFrameDescriptorFlat<1> emptyFrame;

    (void) imuFrame.SetBuffer( 0, imu );
    (void) otherFrame.SetBuffer( 0, other );

    ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
    EXPECT_EQ( QC_STATUS_OK, node.ProcessFrameDescriptor( imuFrame ) );
    EXPECT_EQ( QC_STATUS_OK, node.ProcessFrameDescriptor( imuFrame ) ) << "no buffer, no state";
    EXPECT_EQ( QC_STATUS_INVALID_BUF, node.ProcessFrameDescriptor( otherFrame ) );
    EXPECT_EQ( QC_STATUS_INVALID_BUF, node.ProcessFrameDescriptor( emptyFrame ) );

    ASSERT_EQ( QC_STATUS_OK, node.Stop() );
    EXPECT_EQ( QC_STATUS_OK, node.ProcessFrameDescriptor( imuFrame ) ) << "also after Stop()";
    ASSERT_EQ( QC_STATUS_OK, node.DeInitialize() );
}

/**
 * @brief The callback may give the delivered descriptor back from inside
 * @coverage ImuImpl.cpp, ReleaseFrame from the callback: no lock is held
 */
TEST( NodeImu, ReleaseFromTheCallback )
{
    ScopedMockSensor sensor;
    Imu node;
    ConfigBuilder config;
    QCNodeInit_t init;
    std::mutex lock;
    std::condition_variable cv;
    bool bCalled = false;
    QCStatus_e releaseStatus = QC_STATUS_FAIL;

    init.config = config.Dump();
    init.callback = [&]( const QCNodeEventInfo_t &info ) {
        const QCStatus_e release = node.ProcessFrameDescriptor( info.frameDesc );
        {
            std::lock_guard<std::mutex> guard( lock );
            releaseStatus = release;
            bCalled = true;
        }
        cv.notify_all();
    };
    ASSERT_EQ( QC_STATUS_OK, node.Initialize( init ) );
    ASSERT_EQ( QC_STATUS_OK, node.Start() );
    ASSERT_TRUE( sensor->EmitPacket( FullPacket() ) );
    {
        std::unique_lock<std::mutex> guard( lock );
        ASSERT_TRUE( cv.wait_for( guard, std::chrono::milliseconds( kWaitMs ),
                                  [&]() { return bCalled; } ) );
    }
    EXPECT_EQ( QC_STATUS_OK, releaseStatus );
    ASSERT_EQ( QC_STATUS_OK, node.Stop() );
    ASSERT_EQ( QC_STATUS_OK, node.DeInitialize() );
}

/**
 * @brief A sensor thread feeds the node while the application stops it
 * @coverage ImuImpl.cpp, StopStreaming: the sensor is stopped without a lock the packet callback
 * takes (the mock, like XDA, waits for the callback in flight), then the delivery thread is joined
 */
TEST( NodeImu, StopWhileTheSensorStreams )
{
    for ( int round = 0; round < 20; round++ )
    {
        ScopedMockSensor sensor;
        Imu node;
        Collector collector;
        ConfigBuilder config;
        std::atomic<bool> bFeed{ true };

        config.Set<uint32_t>( "queueSize", 2 );
        ASSERT_NO_FATAL_FAILURE( StartNode( node, config, collector ) );
        std::thread feeder( [&]() {
            while ( bFeed )
            {
                (void) sensor->EmitPacket( FullPacket() );
            }
        } );
        ASSERT_TRUE( collector.WaitForSamples( 5 ) );

        EXPECT_EQ( QC_STATUS_OK, node.Stop() ) << round;
        bFeed = false;
        feeder.join();
        EXPECT_EQ( QC_STATUS_OK, node.DeInitialize() ) << round;
    }
}

// ---------------------------------------------------------------------------
// The time of the sensor: the helpers of source/Library/XsensIface that the wrapper of XDA uses.
// They do not use XDA, so they are covered here with the node.
// ---------------------------------------------------------------------------

/**
 * @brief The first value of the counter is the start of the count, the next ones add up
 * @coverage XsensTime.hpp, SampleTimeUnwrapper
 */
TEST( XsensTime, UnwrapperAddsUp )
{
    SampleTimeUnwrapper unwrapper;

    const uint64_t start = unwrapper.Unwrap( 1000 );
    EXPECT_EQ( 1000u, start );
    EXPECT_EQ( start + 100, unwrapper.Unwrap( 1100 ) );
    EXPECT_EQ( start + 100, unwrapper.Unwrap( 1100 ) ) << "a packet with the same time";
    EXPECT_EQ( start + 12000100, unwrapper.Unwrap( 12001100 ) ) << "after 20 minutes of silence";
}

/**
 * @brief A packet that arrives late steps back
 * @coverage XsensTime.hpp, SampleTimeUnwrapper
 */
TEST( XsensTime, UnwrapperStepsBackForALatePacket )
{
    SampleTimeUnwrapper unwrapper;

    const uint64_t start = unwrapper.Unwrap( 5000 );
    EXPECT_EQ( start + 100, unwrapper.Unwrap( 5100 ) );
    EXPECT_EQ( start + 50, unwrapper.Unwrap( 5050 ) );
    EXPECT_EQ( start + 200, unwrapper.Unwrap( 5200 ) );
}

/**
 * @brief The counter wraps after a day, 864000000 ticks, as XDA takes it
 * @coverage XsensTime.hpp, SampleTimeUnwrapper: it was a step back of a day with the 2^32 wrap
 */
TEST( XsensTime, UnwrapperWrapsAfterADay )
{
    SampleTimeUnwrapper unwrapper;

    const uint64_t start = unwrapper.Unwrap( 863999900u );
    EXPECT_EQ( start + 99, unwrapper.Unwrap( 863999999u ) );
    EXPECT_EQ( start + 100, unwrapper.Unwrap( 0u ) );
    EXPECT_EQ( start + 200, unwrapper.Unwrap( 100u ) );
}

/**
 * @brief Packets that go on for days: the count is exact over every wrap
 * @coverage XsensTime.hpp, SampleTimeUnwrapper: 100 s between two packets, 2.3 days, two wraps at a
 * day, and 12 days, two wraps at 2^32
 */
TEST( XsensTime, UnwrapperFollowsTheCounterOverDays )
{
    const uint64_t step = 1000000;   // 100 s
    const struct
    {
        uint64_t modulus;
        uint64_t startRaw;
        uint64_t packets;
    } counters[] = { { 864000000ULL, 863000000ULL, 2000 },
                     { 4294967296ULL, 4294000000ULL, 10000 } };

    for ( const auto &c : counters )
    {
        SampleTimeUnwrapper unwrapper;
        const uint64_t start = unwrapper.Unwrap( static_cast<uint32_t>( c.startRaw ) );
        bool bExact = true;

        for ( uint64_t i = 1; bExact && ( i <= c.packets ); i++ )
        {
            const uint64_t raw = ( c.startRaw + i * step ) % c.modulus;
            bExact = ( start + i * step ) == unwrapper.Unwrap( static_cast<uint32_t>( raw ) );
            EXPECT_TRUE( bExact ) << "packet " << i << " of the counter that wraps at "
                                  << c.modulus;
        }
    }
}

/**
 * @brief The counter wraps at 2^32 ticks, as the ROS driver takes it
 * @coverage XsensTime.hpp, SampleTimeUnwrapper
 */
TEST( XsensTime, UnwrapperWrapsAt2To32 )
{
    SampleTimeUnwrapper unwrapper;

    const uint64_t start = unwrapper.Unwrap( 4294967200u );
    EXPECT_EQ( start + 95, unwrapper.Unwrap( 4294967295u ) );
    EXPECT_EQ( start + 96, unwrapper.Unwrap( 0u ) );
    EXPECT_EQ( start + 196, unwrapper.Unwrap( 100u ) );
}

/**
 * @brief A new count after Reset()
 * @coverage XsensTime.hpp, SampleTimeUnwrapper
 */
TEST( XsensTime, UnwrapperStartsAgainAfterReset )
{
    SampleTimeUnwrapper unwrapper;

    (void) unwrapper.Unwrap( 100 );
    (void) unwrapper.Unwrap( 200 );
    unwrapper.Reset();
    EXPECT_EQ( 7000u, unwrapper.Unwrap( 7000 ) );
    EXPECT_EQ( 7100u, unwrapper.Unwrap( 7100 ) );
}

/**
 * @brief The UTC time of the sensor
 * @coverage XsensTime.hpp, UtcToNs
 */
TEST( XsensTime, UtcToNs )
{
    uint64_t ns = 0;

    // 2024-02-29 12:34:56.789 UTC, a leap day
    ASSERT_TRUE( UtcToNs( 2024, 2, 29, 12, 34, 56, 789000000, 0x7, ns ) );
    EXPECT_EQ( 1709210096ULL * 1000000000ULL + 789000000ULL, ns );
    // the validity bits above the three are of no concern
    EXPECT_TRUE( UtcToNs( 2024, 2, 29, 12, 34, 56, 0, 0xF, ns ) );
    EXPECT_EQ( 1709210096ULL * 1000000000ULL, ns );
    // the 2nd of January 1970
    ASSERT_TRUE( UtcToNs( 1970, 1, 2, 0, 0, 0, 0, 0x7, ns ) );
    EXPECT_EQ( 86400ULL * 1000000000ULL, ns );
}

/**
 * @brief A UTC time that is not valid, or makes no sense, is not used
 * @coverage XsensTime.hpp, UtcToNs
 */
TEST( XsensTime, UtcToNsRejects )
{
    uint64_t ns = 12345;

    // all of the date, the time of day and the resolved seconds are needed
    const uint8_t incomplete[] = { 0x0, 0x1, 0x2, 0x3, 0x4, 0x5, 0x6 };
    for ( uint8_t valid : incomplete )
    {
        EXPECT_FALSE( UtcToNs( 2024, 2, 29, 12, 34, 56, 0, valid, ns ) )
                << static_cast<int>( valid );
    }
    EXPECT_FALSE( UtcToNs( 2024, 0, 29, 12, 34, 56, 0, 0x7, ns ) ) << "month 0";
    EXPECT_FALSE( UtcToNs( 2024, 13, 29, 12, 34, 56, 0, 0x7, ns ) ) << "month 13";
    EXPECT_FALSE( UtcToNs( 2024, 2, 0, 12, 34, 56, 0, 0x7, ns ) ) << "day 0";
    EXPECT_FALSE( UtcToNs( 2024, 2, 32, 12, 34, 56, 0, 0x7, ns ) ) << "day 32";
    EXPECT_FALSE( UtcToNs( 2024, 2, 29, 24, 34, 56, 0, 0x7, ns ) ) << "hour 24";
    EXPECT_FALSE( UtcToNs( 2024, 2, 29, 12, 60, 56, 0, 0x7, ns ) ) << "minute 60";
    EXPECT_FALSE( UtcToNs( 2024, 2, 29, 12, 34, 61, 0, 0x7, ns ) ) << "second 61";
    EXPECT_FALSE( UtcToNs( 2024, 2, 29, 12, 34, 56, 1000000000u, 0x7, ns ) ) << "a second of ns";
    EXPECT_FALSE( UtcToNs( 1969, 12, 31, 23, 59, 59, 0, 0x7, ns ) ) << "before the epoch";
    EXPECT_FALSE( UtcToNs( 0, 1, 1, 0, 0, 0, 0, 0x7, ns ) ) << "year 0";
    EXPECT_EQ( 12345u, ns ) << "left alone";
}

// The aggregated binary compiles every node's cases into one executable and
// supplies its own main(), so this one is compiled out there.
#ifndef GTEST_QCNODE
#if __CTC__
extern "C" void ctc_append_all( void );
#endif
int main( int argc, char **argv )
{
    ::testing::InitGoogleTest( &argc, argv );
    int nVal = RUN_ALL_TESTS();
#if __CTC__
    ctc_append_all();
#endif
    return nVal;
}
#endif
