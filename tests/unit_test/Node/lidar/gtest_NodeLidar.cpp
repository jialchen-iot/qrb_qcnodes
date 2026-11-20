// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

// Unit tests for the Lidar QCNode. The lidar driver is replaced by
// FakeLidarDriver through the Lidar( DriverFactory_t ) constructor, so every
// case runs on a host without a lidar or a vendor SDK.
//
// Cases are grouped by concern through the suite name:
//
//   NodeLidar              frame assembly, point layout and buffer recycling
//   NodeLidarConfig        rejection of invalid configuration
//   NodeLidarStateMachine  lifecycle calls made out of order, driver failures

#include "gtest/gtest.h"

#include "Mock/FakeLidarDriver.hpp"
#include "QC/Node/Lidar.hpp"
#include "QC/Node/NodeFrameDescriptor.hpp"

#include <cstring>
#include <memory>
#include <string>
#include <time.h>
#include <vector>

using namespace QC;
using namespace QC::Node;
using namespace QC::Memory;
using QC::Library::LidarPoint_t;
using QC::test::FakeLidarState;
using QRB::Memory::PointCloudDescriptor_t;

namespace
{

constexpr uint64_t MS = 1000000ULL;

uint64_t MonotonicNowNs()
{
    struct timespec ts;
    (void) clock_gettime( CLOCK_MONOTONIC, &ts );
    return static_cast<uint64_t>( ts.tv_sec ) * 1000000000ULL + static_cast<uint64_t>( ts.tv_nsec );
}

/** @brief A heap backed PointCloudDescriptor_t holding up to maxPoints points. */
struct HostCloud
{
    std::vector<uint8_t> storage;
    PointCloudDescriptor_t desc;

    HostCloud( uint32_t maxPoints, uint32_t pointStep = 16U )
        : storage( static_cast<size_t>( maxPoints ) * pointStep, 0xABU )
    {
        desc.name = "LidarPoints";
        desc.pBuf = storage.data();
        desc.size = storage.size();
        desc.offset = 0U;
        desc.validSize = 0U;
    }
};

/** @brief What the event callback saw, copied out while the frame was valid. */
struct ReceivedFrame
{
    void *pBuf;
    uint32_t width;
    uint32_t height;
    uint32_t pointStep;
    uint32_t rowStep;
    size_t validSize;
    uint64_t timestampNs;
    bool isDense;
    std::string frameId;
    std::vector<std::string> fieldNames;
    std::vector<uint32_t> fieldOffsets;
    std::vector<uint8_t> bytes;

    float Float( uint32_t point, uint32_t offset ) const
    {
        float v;
        std::memcpy( &v, &bytes[static_cast<size_t>( point ) * pointStep + offset], sizeof( v ) );
        return v;
    }

    uint16_t U16( uint32_t point, uint32_t offset ) const
    {
        uint16_t v;
        std::memcpy( &v, &bytes[static_cast<size_t>( point ) * pointStep + offset], sizeof( v ) );
        return v;
    }

    /** @brief The frame as float32 [width, 4] x, y, z, intensity. */
    std::vector<float> Xyzi() const
    {
        std::vector<float> out;
        for ( uint32_t i = 0; i < width; i++ )
        {
            for ( uint32_t c = 0; c < 4U; c++ )
            {
                out.push_back( Float( i, c * 4U ) );
            }
        }
        return out;
    }
};

DataTree MakeConfig( std::vector<uint32_t> bufferIds = { 0U, 1U } )
{
    DataTree dt;
    dt.Set<std::string>( "static.name", "lidar0" );
    dt.Set<uint32_t>( "static.id", 0U );
    dt.Set<std::string>( "static.driver", "fake" );
    dt.Set<uint32_t>( "static.bufferIds", bufferIds );
    return dt;
}

LidarPoint_t Pt( float x, float y, float z, float intensity = 10.0f, uint32_t offsetNs = 0U,
                 uint16_t ring = 0U )
{
    LidarPoint_t p;
    p.x = x;
    p.y = y;
    p.z = z;
    p.intensity = intensity;
    p.ring = ring;
    p.offsetNs = offsetNs;
    return p;
}

/**
 * @brief A Lidar node wired to a fake driver, its output clouds and a recording callback.
 */
struct LidarHarness
{
    std::shared_ptr<FakeLidarState> pDrv = std::make_shared<FakeLidarState>();
    Lidar lidar{ QC::test::MakeFakeFactory( pDrv ) };
    std::vector<HostCloud> clouds;
    std::vector<ReceivedFrame> frames;
    bool bAutoReturn = false;

    explicit LidarHarness( uint32_t numClouds = 2U, uint32_t maxPoints = 16U,
                           uint32_t pointStep = 16U )
    {
        clouds.reserve( numClouds );   // descriptors are registered by reference
        for ( uint32_t i = 0; i < numClouds; i++ )
        {
            clouds.emplace_back( maxPoints, pointStep );
        }
    }

    QCStatus_e Initialize( DataTree dt )
    {
        QCNodeInit_t config;
        config.config = dt.Dump();
        config.callback = [this]( const QCNodeEventInfo_t &event ) { OnEvent( event ); };
        for ( HostCloud &c : clouds )
        {
            config.buffers.push_back( c.desc );
        }
        return lidar.Initialize( config );
    }

    void OnEvent( const QCNodeEventInfo_t &event )
    {
        PointCloudDescriptor_t *pCloud = dynamic_cast<PointCloudDescriptor_t *>(
                &event.frameDesc.GetBuffer( QC_NODE_LIDAR_POINTS_BUFFER_ID ) );
        ASSERT_NE( nullptr, pCloud );
        EXPECT_EQ( QC_STATUS_OK, event.status );

        ReceivedFrame f;
        f.pBuf = pCloud->pBuf;
        f.width = pCloud->width;
        f.height = pCloud->height;
        f.pointStep = pCloud->pointStep;
        f.rowStep = pCloud->rowStep;
        f.validSize = pCloud->validSize;
        f.timestampNs = pCloud->timestampNs;
        f.isDense = pCloud->isDense;
        f.frameId = pCloud->frameId.CStr();
        for ( uint32_t i = 0; i < pCloud->numFields; i++ )
        {
            f.fieldNames.push_back( pCloud->fields[i].name.CStr() );
            f.fieldOffsets.push_back( pCloud->fields[i].offset );
        }
        const uint8_t *pData = static_cast<const uint8_t *>( pCloud->GetDataPtr() );
        f.bytes.assign( pData, pData + pCloud->validSize );
        frames.push_back( f );

        if ( bAutoReturn )
        {
            EXPECT_EQ( QC_STATUS_OK, Return( f.pBuf ) );
        }
    }

    QCStatus_e Return( void *pBuf )
    {
        for ( HostCloud &c : clouds )
        {
            if ( c.desc.pBuf == pBuf )
            {
                NodeFrameDescriptor frameDesc( 1 );
                (void) frameDesc.SetBuffer( QC_NODE_LIDAR_POINTS_BUFFER_ID, c.desc );
                return lidar.ProcessFrameDescriptor( frameDesc );
            }
        }
        return QC_STATUS_INVALID_BUF;
    }

    LidarMonitor_t Monitor()
    {
        return static_cast<const LidarMonitor_t &>( lidar.GetMonitoringIfs().Get() );
    }
};

}   // namespace

// ---------------------------------------------------------------------------
// Configuration validation
// ---------------------------------------------------------------------------

/**
 * @brief Configuration carrying an empty node name
 * @coverage LidarConfig.cpp, name validation
 */
TEST( NodeLidarConfig, EmptyName )
{
    LidarHarness h;
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.name", "" );

    EXPECT_NE( QC_STATUS_OK, h.Initialize( dt ) );
    EXPECT_EQ( 0, h.pDrv->createCalls );
}

/**
 * @brief Configuration without a driver name
 * @coverage LidarConfig.cpp, driver validation
 */
TEST( NodeLidarConfig, MissingDriver )
{
    LidarHarness h;
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.driver", "" );

    EXPECT_NE( QC_STATUS_OK, h.Initialize( dt ) );
    EXPECT_EQ( 0, h.pDrv->createCalls );
}

/**
 * @brief Configuration without output buffers
 * @coverage LidarConfig.cpp, bufferIds validation
 */
TEST( NodeLidarConfig, EmptyBufferIds )
{
    LidarHarness h;

    EXPECT_NE( QC_STATUS_OK, h.Initialize( MakeConfig( {} ) ) );
}

/**
 * @brief Unknown pointFormat, frameMode and timestampSource values
 * @coverage LidarConfig.cpp, enum validation
 */
TEST( NodeLidarConfig, BadEnums )
{
    const char *keys[] = { "static.pointFormat", "static.frameMode", "static.timestampSource" };
    for ( const char *key : keys )
    {
        LidarHarness h;
        DataTree dt = MakeConfig();
        dt.Set<std::string>( key, "bogus" );

        EXPECT_NE( QC_STATUS_OK, h.Initialize( dt ) ) << key;
    }
}

/**
 * @brief Frame window outside [10, 1000] ms
 * @coverage LidarConfig.cpp, frameIntervalMs validation
 */
TEST( NodeLidarConfig, FrameIntervalOutOfRange )
{
    LidarHarness h;
    DataTree dt = MakeConfig();
    dt.Set<uint32_t>( "static.frameIntervalMs", 5U );

    EXPECT_NE( QC_STATUS_OK, h.Initialize( dt ) );
}

/**
 * @brief frameId longer than QRB_FRAME_ID_MAX_LEN
 * @coverage LidarConfig.cpp, frameId validation
 */
TEST( NodeLidarConfig, FrameIdTooLong )
{
    LidarHarness h;
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.frameId",
                         std::string( QRB::Memory::QRB_FRAME_ID_MAX_LEN + 1U, 'a' ) );

    EXPECT_NE( QC_STATUS_OK, h.Initialize( dt ) );
}

/**
 * @brief bufferIds pointing past QCNodeInit_t::buffers
 * @coverage LidarImpl.cpp, RegisterBuffers range check
 */
TEST( NodeLidarConfig, BufferIdOutOfRange )
{
    LidarHarness h;

    EXPECT_NE( QC_STATUS_OK, h.Initialize( MakeConfig( { 0U, 5U } ) ) );
    EXPECT_EQ( QC_OBJECT_STATE_INITIAL, h.lidar.GetState() );
    EXPECT_EQ( 0, h.pDrv->initCalls );
}

/**
 * @brief An output buffer that is not a PointCloudDescriptor_t
 * @expected QC_STATUS_INVALID_BUF
 */
TEST( NodeLidarConfig, NotAPointCloud )
{
    LidarHarness h( 1U );
    std::vector<uint8_t> storage( 256U );
    BufferDescriptor_t plain;
    plain.pBuf = storage.data();
    plain.size = storage.size();

    QCNodeInit_t config;
    config.config = MakeConfig( { 0U, 1U } ).Dump();
    config.callback = []( const QCNodeEventInfo_t & ) {};
    config.buffers.push_back( h.clouds[0].desc );
    config.buffers.push_back( plain );

    EXPECT_EQ( QC_STATUS_INVALID_BUF, h.lidar.Initialize( config ) );
}

/**
 * @brief An output buffer that cannot hold one point of the configured format
 * @expected QC_STATUS_INVALID_BUF
 */
TEST( NodeLidarConfig, BufferTooSmall )
{
    LidarHarness h( 2U, 1U, 16U );   // room for one 16 B point
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.pointFormat", "xyzirt" );   // 24 B

    EXPECT_EQ( QC_STATUS_INVALID_BUF, h.Initialize( dt ) );
}

/**
 * @brief The driver name and driverConfig object reach the driver
 * @coverage LidarConfig.cpp, LidarImpl.cpp Initialize
 */
TEST( NodeLidarConfig, PassesDriverConfig )
{
    LidarHarness h;
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.driverConfig.sdkConfigPath", "/etc/livox/MID360_config.json" );
    dt.Set<std::string>( "static.driverConfig.lidarIp", "192.168.1.12" );

    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    EXPECT_EQ( "fake", h.pDrv->requestedDriver );
    EXPECT_EQ( 1, h.pDrv->initCalls );

    DataTree got;
    std::string errors;
    ASSERT_EQ( QC_STATUS_OK, got.Load( h.pDrv->driverConfig, errors ) );
    EXPECT_EQ( "/etc/livox/MID360_config.json", got.Get<std::string>( "sdkConfigPath", "" ) );
    EXPECT_EQ( "192.168.1.12", got.Get<std::string>( "lidarIp", "" ) );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief frameMode "driver" with a driver that marks no frame boundary
 * @expected QC_STATUS_BAD_ARGUMENTS, the driver is released
 */
TEST( NodeLidarConfig, DriverModeNeedsFrameBoundary )
{
    LidarHarness h;
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.frameMode", "driver" );

    EXPECT_EQ( QC_STATUS_BAD_ARGUMENTS, h.Initialize( dt ) );
    EXPECT_EQ( 0, h.pDrv->initCalls );
    EXPECT_EQ( 1, h.pDrv->uninitCalls );
}

// ---------------------------------------------------------------------------
// Lifecycle ordering
// ---------------------------------------------------------------------------

/**
 * @brief Start() before Initialize()
 * @expected QC_STATUS_BAD_STATE
 */
TEST( NodeLidarStateMachine, StartInWrongState )
{
    LidarHarness h;

    EXPECT_EQ( QC_STATUS_BAD_STATE, h.lidar.Start() );
}

/**
 * @brief Stop() and DeInitialize() before Initialize()
 * @expected QC_STATUS_BAD_STATE
 */
TEST( NodeLidarStateMachine, StopAndDeInitInWrongState )
{
    LidarHarness h;

    EXPECT_EQ( QC_STATUS_BAD_STATE, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_BAD_STATE, h.lidar.DeInitialize() );
}

/**
 * @brief DeInitialize() while running
 * @expected QC_STATUS_BAD_STATE, the node keeps running
 */
TEST( NodeLidarStateMachine, DeInitWhileRunning )
{
    LidarHarness h;
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    EXPECT_EQ( QC_STATUS_BAD_STATE, h.lidar.DeInitialize() );
    EXPECT_EQ( QC_OBJECT_STATE_RUNNING, h.lidar.GetState() );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief Initialize() twice
 * @expected the second call fails and the driver is created once
 */
TEST( NodeLidarStateMachine, DoubleInitialize )
{
    LidarHarness h;
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );

    EXPECT_EQ( QC_STATUS_BAD_STATE, h.Initialize( MakeConfig() ) );
    EXPECT_EQ( 1, h.pDrv->createCalls );
    EXPECT_EQ( 1, h.pDrv->initCalls );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief Full lifecycle, including a restart after Stop() and a re-Initialize()
 * @expected INITIAL -> READY -> RUNNING -> READY -> RUNNING -> READY -> INITIAL -> READY
 */
TEST( NodeLidarStateMachine, FullLifecycle )
{
    LidarHarness h;
    EXPECT_EQ( QC_OBJECT_STATE_INITIAL, h.lidar.GetState() );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );
    EXPECT_EQ( QC_OBJECT_STATE_READY, h.lidar.GetState() );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );
    EXPECT_EQ( QC_OBJECT_STATE_RUNNING, h.lidar.GetState() );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_OBJECT_STATE_READY, h.lidar.GetState() );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
    EXPECT_EQ( QC_OBJECT_STATE_INITIAL, h.lidar.GetState() );
    EXPECT_EQ( 2, h.pDrv->startCalls );
    EXPECT_EQ( 2, h.pDrv->stopCalls );
    EXPECT_EQ( 1, h.pDrv->uninitCalls );
    EXPECT_FALSE( static_cast<bool>( h.pDrv->packetCb ) );

    // The driver is created again on the next Initialize().
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );
    EXPECT_EQ( 2, h.pDrv->createCalls );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief The driver fails to initialize
 * @expected its status is returned and the node stays INITIAL
 */
TEST( NodeLidarStateMachine, DriverInitFails )
{
    LidarHarness h;
    h.pDrv->initResult = QC_STATUS_FAIL;

    EXPECT_EQ( QC_STATUS_FAIL, h.Initialize( MakeConfig() ) );
    EXPECT_EQ( QC_OBJECT_STATE_INITIAL, h.lidar.GetState() );
    EXPECT_EQ( 1, h.pDrv->uninitCalls );
}

/**
 * @brief The driver fails to start
 * @expected its status is returned and the node stays READY
 */
TEST( NodeLidarStateMachine, DriverStartFails )
{
    LidarHarness h;
    h.pDrv->startResult = QC_STATUS_FAIL;
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );

    EXPECT_EQ( QC_STATUS_FAIL, h.lidar.Start() );
    EXPECT_EQ( QC_OBJECT_STATE_READY, h.lidar.GetState() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief A driver name the factory does not know, e.g. built without its SDK
 * @expected QC_STATUS_UNSUPPORTED
 */
TEST( NodeLidarStateMachine, UnknownDriver )
{
    LidarHarness h;
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.driver", "livox" );

    EXPECT_EQ( QC_STATUS_UNSUPPORTED, h.Initialize( dt ) );
    EXPECT_EQ( QC_OBJECT_STATE_INITIAL, h.lidar.GetState() );
}

/**
 * @brief Packets arriving while not running are ignored
 * @coverage LidarImpl.cpp, OnPacket state gate
 */
TEST( NodeLidarStateMachine, PacketsIgnoredWhenNotRunning )
{
    LidarHarness h;
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );

    h.pDrv->Feed( 0U, { Pt( 1, 2, 3 ) } );
    h.pDrv->Feed( 200U * MS, { Pt( 1, 2, 3 ) } );

    EXPECT_TRUE( h.frames.empty() );
    EXPECT_EQ( 0U, h.Monitor().packetsReceived );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief Device events from the driver show up in the monitoring data
 * @coverage LidarImpl.cpp, OnDriverEvent
 */
TEST( NodeLidarStateMachine, DeviceEvents )
{
    LidarHarness h;
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );
    EXPECT_EQ( QC_LIDAR_DEVICE_UNKNOWN, h.Monitor().deviceState );

    h.pDrv->Event( Library::LIDAR_DRIVER_EVENT_DEVICE_CONNECTED );
    EXPECT_EQ( QC_LIDAR_DEVICE_CONNECTED, h.Monitor().deviceState );
    h.pDrv->Event( Library::LIDAR_DRIVER_EVENT_DEVICE_CONFIG_FAILED );
    EXPECT_EQ( QC_LIDAR_DEVICE_CONFIG_FAILED, h.Monitor().deviceState );
    EXPECT_EQ( 1U, h.Monitor().deviceConfigErrors );
    h.pDrv->Event( Library::LIDAR_DRIVER_EVENT_DEVICE_STREAMING );
    EXPECT_EQ( QC_LIDAR_DEVICE_STREAMING, h.Monitor().deviceState );

    LidarMonitor_t placed;
    uint32_t size = 1U;
    EXPECT_EQ( QC_STATUS_OUT_OF_BOUND, h.lidar.GetMonitoringIfs().Place( &placed, size ) );
    EXPECT_EQ( sizeof( LidarMonitor_t ), size );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.GetMonitoringIfs().Place( &placed, size ) );
    EXPECT_EQ( QC_LIDAR_DEVICE_STREAMING, placed.deviceState );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

// ---------------------------------------------------------------------------
// Frame assembly and buffer recycling
// ---------------------------------------------------------------------------

/**
 * @brief Packets inside one window form one frame, the next window closes it
 * @coverage LidarImpl.cpp, OnPacket / AppendPoints / CloseFrame / Publish
 */
TEST( NodeLidar, OneFrame )
{
    LidarHarness h;
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    const uint64_t t0 = 1000U * MS;
    const uint64_t before = MonotonicNowNs();
    h.pDrv->Feed( t0, { Pt( 1, 2, 3, 50 ), Pt( 4, 5, 6, 60 ) } );
    const uint64_t after = MonotonicNowNs();
    h.pDrv->Feed( t0 + 50U * MS, { Pt( 7, 8, 9, 70 ) } );
    EXPECT_TRUE( h.frames.empty() );

    h.pDrv->Feed( t0 + 100U * MS, { Pt( 0.5f, 0.5f, 0.5f ) } );   // opens the next frame
    ASSERT_EQ( 1U, h.frames.size() );

    const ReceivedFrame &f = h.frames[0];
    EXPECT_EQ( 3U, f.width );
    EXPECT_EQ( 1U, f.height );
    EXPECT_EQ( 16U, f.pointStep );
    EXPECT_EQ( 3U * 16U, f.rowStep );
    EXPECT_EQ( 3U * 16U, f.validSize );
    EXPECT_TRUE( f.isDense );
    EXPECT_EQ( "lidar", f.frameId );
    // Default timestampSource "host": CLOCK_MONOTONIC at the first packet.
    EXPECT_LE( before, f.timestampNs );
    EXPECT_GE( after, f.timestampNs );
    const std::vector<float> expected = { 1, 2, 3, 50, 4, 5, 6, 60, 7, 8, 9, 70 };
    EXPECT_EQ( expected, f.Xyzi() );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief The xyzi layout is described in the descriptor fields
 * @coverage LidarImpl.cpp, SetLayout
 */
TEST( NodeLidar, XyziFields )
{
    LidarHarness h;
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.frameId", "livox_frame" );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    h.pDrv->Feed( 0U, { Pt( 1, 1, 1 ) } );
    h.pDrv->Feed( 100U * MS, {} );
    ASSERT_EQ( 1U, h.frames.size() );

    const std::vector<std::string> names = { "x", "y", "z", "intensity" };
    const std::vector<uint32_t> offsets = { 0U, 4U, 8U, 12U };
    EXPECT_EQ( names, h.frames[0].fieldNames );
    EXPECT_EQ( offsets, h.frames[0].fieldOffsets );
    EXPECT_EQ( "livox_frame", h.frames[0].frameId );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief xyzit carries each point's time relative to the frame start
 * @coverage LidarImpl.cpp, AppendPoints xyzit branch
 */
TEST( NodeLidar, XyzitTime )
{
    LidarHarness h( 2U, 16U, 20U );
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.pointFormat", "xyzit" );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    h.pDrv->Feed( 0U, { Pt( 1, 1, 1, 1, 0U ), Pt( 2, 2, 2, 2, 1000000U ) } );
    h.pDrv->Feed( 40U * MS, { Pt( 3, 3, 3, 3, 0U ) } );
    h.pDrv->Feed( 100U * MS, { Pt( 4, 4, 4 ) } );
    ASSERT_EQ( 1U, h.frames.size() );

    const ReceivedFrame &f = h.frames[0];
    ASSERT_EQ( 3U, f.width );
    EXPECT_EQ( 20U, f.pointStep );
    EXPECT_EQ( "time", f.fieldNames.back() );
    EXPECT_FLOAT_EQ( 0.0f, f.Float( 0, 16 ) );
    EXPECT_FLOAT_EQ( 0.001f, f.Float( 1, 16 ) );
    EXPECT_FLOAT_EQ( 0.040f, f.Float( 2, 16 ) );
    EXPECT_FLOAT_EQ( 3.0f, f.Float( 2, 12 ) );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief xyzirt carries ring as uint16 at 16 and time as float32 at 20
 * @coverage LidarImpl.cpp, AppendPoints xyzirt branch
 */
TEST( NodeLidar, XyzirtRing )
{
    LidarHarness h( 2U, 16U, 24U );
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.pointFormat", "xyzirt" );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    h.pDrv->Feed( 0U, { Pt( 1, 1, 1, 1, 0U, 0U ), Pt( 2, 2, 2, 2, 2000000U, 3U ) } );
    h.pDrv->Feed( 100U * MS, {} );
    ASSERT_EQ( 1U, h.frames.size() );

    const ReceivedFrame &f = h.frames[0];
    ASSERT_EQ( 2U, f.width );
    EXPECT_EQ( 24U, f.pointStep );
    const std::vector<std::string> names = { "x", "y", "z", "intensity", "ring", "time" };
    const std::vector<uint32_t> offsets = { 0U, 4U, 8U, 12U, 16U, 20U };
    EXPECT_EQ( names, f.fieldNames );
    EXPECT_EQ( offsets, f.fieldOffsets );
    EXPECT_EQ( 0U, f.U16( 0, 16 ) );
    EXPECT_EQ( 3U, f.U16( 1, 16 ) );
    EXPECT_EQ( 0U, f.U16( 1, 18 ) );   // padding is zeroed
    EXPECT_FLOAT_EQ( 0.002f, f.Float( 1, 20 ) );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief timestampSource "sensor" stamps the frame with the first packet's sensor time
 * @coverage LidarImpl.cpp, OpenFrame
 */
TEST( NodeLidar, SensorTimestamp )
{
    LidarHarness h;
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.timestampSource", "sensor" );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    h.pDrv->Feed( 1234U * MS, { Pt( 1, 1, 1 ) } );
    h.pDrv->Feed( 1300U * MS, { Pt( 2, 2, 2 ) } );
    h.pDrv->Feed( 1334U * MS, {} );
    ASSERT_EQ( 1U, h.frames.size() );
    EXPECT_EQ( 1234U * MS, h.frames[0].timestampNs );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief frameMode "driver" closes on bFrameEnd, frameIntervalMs stays an upper bound
 * @coverage LidarImpl.cpp, OnPacket driver frame mode
 */
TEST( NodeLidar, DriverFrameBoundary )
{
    LidarHarness h;
    h.pDrv->bFrameBoundary = true;
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.frameMode", "driver" );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    h.pDrv->Feed( 0U, { Pt( 1, 1, 1 ) } );
    h.pDrv->Feed( 10U * MS, { Pt( 2, 2, 2 ) }, true, true );   // frame end
    ASSERT_EQ( 1U, h.frames.size() );
    EXPECT_EQ( 2U, h.frames[0].width );

    // No frame end within frameIntervalMs: the window closes the frame.
    h.pDrv->Feed( 20U * MS, { Pt( 3, 3, 3 ) } );
    h.pDrv->Feed( 120U * MS, { Pt( 4, 4, 4 ) } );
    ASSERT_EQ( 2U, h.frames.size() );
    EXPECT_EQ( 1U, h.frames[1].width );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief In time frame mode bFrameEnd is ignored
 * @coverage LidarImpl.cpp, OnPacket time frame mode
 */
TEST( NodeLidar, FrameEndIgnoredInTimeMode )
{
    LidarHarness h;
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    h.pDrv->Feed( 0U, { Pt( 1, 1, 1 ) }, true, true );
    h.pDrv->Feed( 10U * MS, { Pt( 2, 2, 2 ) }, true, true );
    EXPECT_TRUE( h.frames.empty() );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief (0,0,0) points are dropped by default and kept when disabled
 * @coverage LidarImpl.cpp, AppendPoints zero point filter
 */
TEST( NodeLidar, ZeroPointFilter )
{
    for ( bool bFilter : { true, false } )
    {
        LidarHarness h;
        DataTree dt = MakeConfig();
        dt.Set<bool>( "static.filterZeroPoints", bFilter );
        ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
        ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

        h.pDrv->Feed( 0U, { Pt( 0, 0, 0 ), Pt( 1, 0, 0 ) } );
        h.pDrv->Feed( 100U * MS, {} );
        ASSERT_EQ( 1U, h.frames.size() );
        EXPECT_EQ( bFilter ? 1U : 2U, h.frames[0].width );

        EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
        EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
    }
}

/**
 * @brief Points beyond the buffer capacity are dropped and counted
 * @coverage LidarImpl.cpp, AppendPoints capacity check
 */
TEST( NodeLidar, CloudFull )
{
    LidarHarness h( 2U, 2U );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    h.pDrv->Feed( 0U, { Pt( 1, 1, 1 ), Pt( 2, 2, 2 ), Pt( 3, 3, 3 ) } );
    h.pDrv->Feed( 100U * MS, {} );
    ASSERT_EQ( 1U, h.frames.size() );
    EXPECT_EQ( 2U, h.frames[0].width );
    EXPECT_EQ( 1U, h.Monitor().pointsDropped );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief With every buffer held by the consumer, windows are dropped; handing one back resumes
 * @coverage LidarImpl.cpp, OpenFrame without free slot, ProcessFrameDescriptor
 */
TEST( NodeLidar, BufferRecycling )
{
    LidarHarness h( 1U );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig( { 0U } ) ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    h.pDrv->Feed( 0U, { Pt( 1, 1, 1 ) } );          // frame 0 opens in the only buffer
    h.pDrv->Feed( 100U * MS, { Pt( 2, 2, 2 ) } );   // frame 0 out, window [100, 200) dropped
    h.pDrv->Feed( 200U * MS, { Pt( 3, 3, 3 ) } );   // still held, window [200, 300) dropped
    ASSERT_EQ( 1U, h.frames.size() );
    EXPECT_EQ( 2U, h.Monitor().framesDropped );

    EXPECT_EQ( QC_STATUS_OK, h.Return( h.frames[0].pBuf ) );
    EXPECT_EQ( 0U, h.clouds[0].desc.width );   // reset on release
    EXPECT_EQ( 0U, h.clouds[0].desc.validSize );
    EXPECT_EQ( QC_STATUS_ALREADY, h.Return( h.frames[0].pBuf ) );

    h.pDrv->Feed( 300U * MS, { Pt( 4, 4, 4 ) } );   // frame 1 opens in the returned buffer
    h.pDrv->Feed( 400U * MS, {} );                  // frame 1 out, window [400, 500) dropped
    ASSERT_EQ( 2U, h.frames.size() );
    const std::vector<float> expected = { 4, 4, 4, 10 };
    EXPECT_EQ( expected, h.frames[1].Xyzi() );

    LidarMonitor_t mon = h.Monitor();
    EXPECT_EQ( 2U, mon.framesPublished );
    EXPECT_EQ( 3U, mon.framesDropped );
    EXPECT_EQ( 5U, mon.packetsReceived );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief A buffer handed back from inside the event callback is reused for the next frame
 * @coverage LidarImpl.cpp, OnPacket publishes before opening the next frame
 */
TEST( NodeLidar, ReturnFromCallback )
{
    LidarHarness h( 1U );
    h.bAutoReturn = true;
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig( { 0U } ) ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    for ( uint64_t i = 0; i < 5U; i++ )
    {
        h.pDrv->Feed( i * 100U * MS, { Pt( 1, 1, 1 ) } );
    }
    EXPECT_EQ( 4U, h.frames.size() );
    EXPECT_EQ( 0U, h.Monitor().framesDropped );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief A buffer that was never registered is rejected
 * @expected QC_STATUS_INVALID_BUF
 */
TEST( NodeLidar, ReturnUnknownBuffer )
{
    LidarHarness h;
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    HostCloud stranger( 16U );
    NodeFrameDescriptor frameDesc( 1 );
    (void) frameDesc.SetBuffer( QC_NODE_LIDAR_POINTS_BUFFER_ID, stranger.desc );
    EXPECT_EQ( QC_STATUS_INVALID_BUF, h.lidar.ProcessFrameDescriptor( frameDesc ) );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief Stop() discards the half assembled frame and frees its buffer
 * @coverage LidarImpl.cpp, DiscardOpenFrameLocked
 */
TEST( NodeLidar, StopDiscardsOpenFrame )
{
    LidarHarness h( 1U );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig( { 0U } ) ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    h.pDrv->Feed( 0U, { Pt( 1, 1, 1 ) } );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_TRUE( h.frames.empty() );

    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );
    h.pDrv->Feed( 1000U * MS, { Pt( 2, 2, 2 ) } );
    h.pDrv->Feed( 1100U * MS, {} );
    ASSERT_EQ( 1U, h.frames.size() );   // the only buffer was free again
    EXPECT_EQ( 1U, h.frames[0].width );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief A timestamp going backwards (time sync locking) closes the open frame
 * @coverage LidarImpl.cpp, OnPacket backwards timestamp
 */
TEST( NodeLidar, TimestampGoesBackwards )
{
    LidarHarness h;
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    h.pDrv->Feed( 5000U * MS, { Pt( 1, 1, 1 ) }, false );
    h.pDrv->Feed( 10U * MS, { Pt( 2, 2, 2 ) }, true );
    ASSERT_EQ( 1U, h.frames.size() );
    EXPECT_EQ( 1U, h.frames[0].width );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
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
