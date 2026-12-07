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
//   NodeLidarThreading     the delivery thread: callback off the driver thread, Stop()
//
// The callback runs on the node's delivery thread. The harness waits after each
// Feed() / FeedImu() until the node has delivered every queued event, so the
// cases read the frames the callback recorded without a race.

#include "gtest/gtest.h"

#include "Mock/FakeLidarDriver.hpp"
#include "QC/Node/Lidar.hpp"
#include "QC/Node/NodeFrameDescriptor.hpp"

#include <atomic>
#include <chrono>
#include <cstring>
#include <future>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <time.h>
#include <vector>

using namespace QC;
using namespace QC::Node;
using namespace QC::Memory;
using QC::Library::LidarPoint_t;
using QC::test::FakeLidarState;
using QRB::Memory::ImuDescriptor_t;
using QRB::Memory::PointCloudDescriptor_t;
using QRB::Memory::Vendor::Livox::CustomMsgDescriptor_t;
using QRB::Memory::Vendor::Livox::CustomPoint_t;

namespace
{

constexpr uint64_t MS = 1000000ULL;

uint64_t HostNowNs()
{
    struct timespec ts;
    (void) clock_gettime( CLOCK_REALTIME, &ts );
    return static_cast<uint64_t>( ts.tv_sec ) * 1000000000ULL + static_cast<uint64_t>( ts.tv_nsec );
}

/**
 * @brief A heap backed output buffer holding up to maxPoints points: a CustomMsgDescriptor_t
 *        (pointFormat livox_custom) or a PointCloudDescriptor_t (livox).
 */
struct HostCloud
{
    std::vector<uint8_t> storage;
    PointCloudDescriptor_t desc;   // livox
    CustomMsgDescriptor_t custom;  // livox_custom
    bool bCustom;

    HostCloud( uint32_t maxPoints, uint32_t pointStep = 26U, bool bCustomMsg = false )
        : storage( static_cast<size_t>( maxPoints ) * pointStep, 0xABU ), bCustom( bCustomMsg )
    {
        BufferDescriptor_t &d = Desc();
        (void) d.name.Assign( "LidarPoints" );
        d.pBuf = storage.data();
        d.size = storage.size();
        d.offset = 0U;
        d.validSize = 0U;
    }

    /** @brief The descriptor given to the node. */
    BufferDescriptor_t &Desc()
    {
        return bCustom ? static_cast<BufferDescriptor_t &>( custom )
                       : static_cast<BufferDescriptor_t &>( desc );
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
    // CustomMsgDescriptor_t only: width is pointNum, pointStep sizeof( CustomPoint_t ).
    bool bCustom;
    uint64_t timebase;
    uint32_t lidarId;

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

    uint32_t U32( uint32_t point, uint32_t offset ) const
    {
        uint32_t v;
        std::memcpy( &v, &bytes[static_cast<size_t>( point ) * pointStep + offset], sizeof( v ) );
        return v;
    }

    uint8_t U8( uint32_t point, uint32_t offset ) const
    {
        return bytes[static_cast<size_t>( point ) * pointStep + offset];
    }

    double F64( uint32_t point, uint32_t offset ) const
    {
        double v;
        std::memcpy( &v, &bytes[static_cast<size_t>( point ) * pointStep + offset], sizeof( v ) );
        return v;
    }

    /** @brief x, y, z, intensity of every point of a livox frame, as float32 [width, 4]. */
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

DataTree OutputBuffersEntry( const std::string &name, const std::vector<uint32_t> &bufferIds )
{
    DataTree entry;
    entry.Set<std::string>( "name", name );
    std::vector<uint32_t> ids = bufferIds;   // DataTree::Set takes a non-const reference
    entry.Set<uint32_t>( "bufferIds", ids );
    return entry;
}

/** @brief Sets static.outputBuffers: lidar, and imu when @p imuIds is not empty. */
void SetOutputBuffers( DataTree &dt, const std::vector<uint32_t> &lidarIds,
                       const std::vector<uint32_t> &imuIds = {} )
{
    std::vector<DataTree> outputs;
    outputs.push_back( OutputBuffersEntry( "lidar", lidarIds ) );
    if ( !imuIds.empty() )
    {
        outputs.push_back( OutputBuffersEntry( "imu", imuIds ) );
    }
    dt.Set( "static.outputBuffers", outputs );
}

/** @brief Sets static.globalBufferIdMap: lidar at @p lidarSlot, imu at @p imuSlot. */
void SetGlobalBufferIdMap( DataTree &dt, uint32_t lidarSlot, uint32_t imuSlot )
{
    std::vector<DataTree> map( 2 );
    map[0].Set<std::string>( "name", "lidar" );
    map[0].Set<uint32_t>( "id", lidarSlot );
    map[1].Set<std::string>( "name", "imu" );
    map[1].Set<uint32_t>( "id", imuSlot );
    dt.Set( "static.globalBufferIdMap", map );
}

DataTree MakeConfig( std::vector<uint32_t> bufferIds = { 0U, 1U },
                     std::vector<uint32_t> imuBufferIds = {} )
{
    DataTree dt;
    dt.Set<std::string>( "static.name", "lidar0" );
    dt.Set<uint32_t>( "static.id", 0U );
    dt.Set<std::string>( "static.driver", "fake" );
    SetOutputBuffers( dt, bufferIds, imuBufferIds );
    dt.Set<std::string>( "static.pointFormat", "livox" );   // the 26 B harness default
    return dt;
}

LidarPoint_t Pt( float x, float y, float z, float intensity = 10.0f, uint32_t offsetNs = 0U,
                 uint16_t ring = 0U, uint8_t tag = 0U )
{
    LidarPoint_t p;
    p.x = x;
    p.y = y;
    p.z = z;
    p.intensity = intensity;
    p.ring = ring;
    p.tag = tag;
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
    std::vector<ImuDescriptor_t> imus;   // QCNodeInit_t::buffers after the clouds
    std::vector<ReceivedFrame> frames;
    std::vector<ImuDescriptor_t> imuEvents;          // copies of the published samples
    std::vector<const ImuDescriptor_t *> imuEventPtrs;   // and the descriptors they came in
    bool bAutoReturn = false;
    std::function<void()> onEvent;   // called first in each callback, on the delivery thread
    uint32_t pointsSlot = QC_NODE_LIDAR_POINTS_BUFFER_ID;   // globalBufferIdMap in use
    uint32_t imuSlot = QC_NODE_LIDAR_IMU_BUFFER_ID;

    /** @brief pointStep 20 (livox_custom) gives CustomMsgDescriptor_t buffers, else
     *         PointCloudDescriptor_t (livox, 26). */
    explicit LidarHarness( uint32_t numClouds = 2U, uint32_t maxPoints = 16U,
                           uint32_t pointStep = 26U, uint32_t numImus = 0U )
    {
        const bool bCustom = ( sizeof( CustomPoint_t ) == pointStep );
        clouds.reserve( numClouds );   // descriptors are registered by reference
        for ( uint32_t i = 0; i < numClouds; i++ )
        {
            clouds.emplace_back( maxPoints, pointStep, bCustom );
        }
        imus.resize( numImus );
        pDrv->afterFeed = [this]() { WaitDelivered(); };
    }

    /** @brief Waits until the node has delivered every queued event. */
    void WaitDelivered()
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds( 5 );
        while ( ( 0U != Monitor().eventsQueued ) &&
               ( std::chrono::steady_clock::now() < deadline ) )
        {
            std::this_thread::sleep_for( std::chrono::milliseconds( 1 ) );
        }
        EXPECT_EQ( 0U, Monitor().eventsQueued );
    }

    /** @brief QCNodeInit_t::buffers index of IMU descriptor i. */
    uint32_t ImuId( uint32_t i ) const { return static_cast<uint32_t>( clouds.size() ) + i; }

    QCStatus_e Initialize( DataTree dt )
    {
        QCNodeInit_t config;
        config.config = dt.Dump();
        config.callback = [this]( const QCNodeEventInfo_t &event ) { OnEvent( event ); };
        for ( HostCloud &c : clouds )
        {
            config.buffers.push_back( c.Desc() );
        }
        for ( ImuDescriptor_t &imu : imus )
        {
            config.buffers.push_back( imu );
        }
        return lidar.Initialize( config );
    }

    void OnEvent( const QCNodeEventInfo_t &event )
    {
        if ( onEvent )
        {
            onEvent();
        }
        ImuDescriptor_t *pImu = dynamic_cast<ImuDescriptor_t *>(
                &event.frameDesc.GetBuffer( imuSlot ) );
        if ( nullptr != pImu )
        {
            EXPECT_EQ( QC_STATUS_OK, event.status );
            imuEvents.push_back( *pImu );
            imuEventPtrs.push_back( pImu );
            if ( bAutoReturn )
            {
                EXPECT_EQ( QC_STATUS_OK, ReturnImu( pImu ) );
            }
            return;
        }

        QCBufferDescriptorBase_t &points = event.frameDesc.GetBuffer( pointsSlot );
        CustomMsgDescriptor_t *pMsg = dynamic_cast<CustomMsgDescriptor_t *>( &points );
        PointCloudDescriptor_t *pCloud = dynamic_cast<PointCloudDescriptor_t *>( &points );
        ASSERT_TRUE( ( nullptr != pMsg ) || ( nullptr != pCloud ) );
        EXPECT_EQ( QC_STATUS_OK, event.status );

        ReceivedFrame f{};
        if ( nullptr != pMsg )
        {
            f.bCustom = true;
            f.pBuf = pMsg->pBuf;
            f.width = pMsg->pointNum;
            f.height = 1U;
            f.pointStep = static_cast<uint32_t>( sizeof( CustomPoint_t ) );
            f.rowStep = f.width * f.pointStep;
            f.validSize = pMsg->validSize;
            f.timestampNs = pMsg->timestampNs;
            f.timebase = pMsg->timebase;
            f.lidarId = pMsg->lidarId;
            f.isDense = true;
            f.frameId = pMsg->frameId.CStr();
            const uint8_t *pData = static_cast<const uint8_t *>( pMsg->GetDataPtr() );
            f.bytes.assign( pData, pData + pMsg->validSize );
            frames.push_back( f );
            if ( bAutoReturn )
            {
                EXPECT_EQ( QC_STATUS_OK, Return( f.pBuf ) );
            }
            return;
        }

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
            if ( c.Desc().pBuf == pBuf )
            {
                NodeFrameDescriptor frameDesc( pointsSlot + 1U );
                (void) frameDesc.SetBuffer( pointsSlot, c.Desc() );
                return lidar.ProcessFrameDescriptor( frameDesc );
            }
        }
        return QC_STATUS_INVALID_BUF;
    }

    QCStatus_e ReturnImu( const ImuDescriptor_t *pImu )
    {
        for ( ImuDescriptor_t &imu : imus )
        {
            if ( &imu == pImu )
            {
                NodeFrameDescriptor frameDesc( imuSlot + 1U );
                (void) frameDesc.SetBuffer( imuSlot, imu );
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
 * @brief imu outputBuffers that are not ImuDescriptor_t, out of range or listed twice
 * @coverage LidarImpl.cpp, RegisterImuBuffers
 */
TEST( NodeLidarConfig, BadImuBuffers )
{
    {
        LidarHarness h( 2U, 16U, 26U, 1U );
        DataTree dt = MakeConfig( { 0U }, { 1U } );   // a cloud
        EXPECT_EQ( QC_STATUS_INVALID_BUF, h.Initialize( dt ) );
    }
    {
        LidarHarness h( 2U, 16U, 26U, 1U );
        DataTree dt = MakeConfig( { 0U, 1U }, { h.ImuId( 1 ) } );
        EXPECT_EQ( QC_STATUS_OUT_OF_BOUND, h.Initialize( dt ) );
    }
    {
        LidarHarness h( 2U, 16U, 26U, 1U );
        DataTree dt = MakeConfig( { 0U, 1U }, { h.ImuId( 0 ), h.ImuId( 0 ) } );
        EXPECT_EQ( QC_STATUS_BAD_ARGUMENTS, h.Initialize( dt ) );
        EXPECT_EQ( QC_OBJECT_STATE_INITIAL, h.lidar.GetState() );
    }
    {
        LidarHarness h( 2U, 16U, 26U, 1U );
        DataTree dt = MakeConfig();
        dt.Set<std::string>( "static.imuFrameId", "" );
        EXPECT_NE( QC_STATUS_OK, h.Initialize( dt ) );
    }
}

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
 * @coverage LidarConfig.cpp, outputBuffers validation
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
    // Only the livox_ros_driver2 point formats are offered.
    for ( const char *format : { "xyzi", "xyzit", "xyzirt" } )
    {
        LidarHarness h;
        DataTree dt = MakeConfig();
        dt.Set<std::string>( "static.pointFormat", format );

        EXPECT_EQ( QC_STATUS_BAD_ARGUMENTS, h.Initialize( dt ) ) << format;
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
 * @brief lidar outputBuffers pointing past QCNodeInit_t::buffers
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
    LidarHarness h( 0U );
    h.clouds.reserve( 2U );
    h.clouds.emplace_back( 1U, 20U );   // PointCloudDescriptor_t with room for 20 B only
    h.clouds.emplace_back( 1U, 20U );
    DataTree dt = MakeConfig();         // livox, 26 B

    EXPECT_EQ( QC_STATUS_INVALID_BUF, h.Initialize( dt ) );
}

/**
 * @brief The lidar buffers must be of the type of pointFormat: CustomMsgDescriptor_t for
 *        livox_custom, PointCloudDescriptor_t for livox
 * @expected QC_STATUS_INVALID_BUF
 * @coverage LidarImpl.cpp, RegisterBuffers
 */
TEST( NodeLidarConfig, DescriptorTypeFollowsPointFormat )
{
    {
        LidarHarness h( 2U, 16U, 26U );   // PointCloudDescriptor_t
        DataTree dt = MakeConfig();
        dt.Set<std::string>( "static.pointFormat", "livox_custom" );
        EXPECT_EQ( QC_STATUS_INVALID_BUF, h.Initialize( dt ) );
        EXPECT_EQ( 0, h.pDrv->initCalls );
    }
    {
        LidarHarness h( 2U, 16U, 20U );   // CustomMsgDescriptor_t
        DataTree dt = MakeConfig();      // livox
        EXPECT_EQ( QC_STATUS_INVALID_BUF, h.Initialize( dt ) );
        EXPECT_EQ( 0, h.pDrv->initCalls );
    }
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
 * @coverage LidarImpl.cpp, OnPacket / AppendPoints / CloseFrameLocked / DeliveryLoop
 */
TEST( NodeLidar, OneFrame )
{
    LidarHarness h;
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.timestampSource", "host" );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    const uint64_t t0 = 1000U * MS;
    const uint64_t before = HostNowNs();
    h.pDrv->Feed( t0, { Pt( 1, 2, 3, 50 ), Pt( 4, 5, 6, 60 ) } );
    const uint64_t after = HostNowNs();
    h.pDrv->Feed( t0 + 50U * MS, { Pt( 7, 8, 9, 70 ) } );
    EXPECT_TRUE( h.frames.empty() );

    h.pDrv->Feed( t0 + 100U * MS, { Pt( 0.5f, 0.5f, 0.5f ) } );   // opens the next frame
    ASSERT_EQ( 1U, h.frames.size() );

    const ReceivedFrame &f = h.frames[0];
    EXPECT_EQ( 3U, f.width );
    EXPECT_EQ( 1U, f.height );
    EXPECT_EQ( 26U, f.pointStep );
    EXPECT_EQ( 3U * 26U, f.rowStep );
    EXPECT_EQ( 3U * 26U, f.validSize );
    EXPECT_TRUE( f.isDense );
    EXPECT_EQ( "livox_frame", f.frameId );   // default, as the livox_ros_driver2 launch files
    // timestampSource "host": CLOCK_REALTIME at the first packet.
    EXPECT_LE( before, f.timestampNs );
    EXPECT_GE( after, f.timestampNs );
    const std::vector<float> expected = { 1, 2, 3, 50, 4, 5, 6, 60, 7, 8, 9, 70 };
    EXPECT_EQ( expected, f.Xyzi() );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief Without options the output is what livox_ros_driver2 publishes with
 *        msg_MID360_launch.py (xfer_format 1): livox_custom 20 B (CustomPoint), livox_frame,
 *        device time while synced else host time,
 *        zero points kept, IMU in g
 * @coverage LidarConfig.cpp defaults, LidarImpl.cpp OnImu
 */
TEST( NodeLidar, RosDefaults )
{
    LidarHarness h( 2U, 16U, 20U, 1U );
    DataTree dt;
    dt.Set<std::string>( "static.name", "lidar0" );
    dt.Set<uint32_t>( "static.id", 0U );
    dt.Set<std::string>( "static.driver", "fake" );
    SetOutputBuffers( dt, { 0U, 1U }, { h.ImuId( 0 ) } );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    const uint64_t t0 = 3000U * MS;
    h.pDrv->Feed( t0, { Pt( 0, 0, 0 ), Pt( 1, 1, 1 ) } );
    h.pDrv->FeedImu( t0 + 5U * MS, 0.5f, 1.0f );
    h.pDrv->Feed( t0 + 100U * MS, {} );
    ASSERT_EQ( 1U, h.frames.size() );
    const ReceivedFrame &f = h.frames[0];
    EXPECT_TRUE( f.bCustom );   // pointFormat livox_custom = Vendor::Livox::CustomMsgDescriptor_t
    EXPECT_EQ( 2U, f.width );   // (0, 0, 0) kept
    EXPECT_EQ( "livox_frame", f.frameId );
    EXPECT_EQ( t0, f.timestampNs );   // synced: device time of the first point

    ASSERT_EQ( 1U, h.imuEvents.size() );
    const ImuDescriptor_t &imu = h.imuEvents[0];
    EXPECT_STREQ( "livox_frame", imu.frameId.CStr() );
    EXPECT_EQ( t0 + 5U * MS, imu.timestampNs );
    EXPECT_DOUBLE_EQ( 1.0, imu.linear_acceleration.z );   // g
    EXPECT_DOUBLE_EQ( 0.5, imu.angular_velocity.z );      // rad/s
    EXPECT_DOUBLE_EQ( 1.0, imu.orientation.w );
    for ( int i = 0; i < 9; i++ )
    {
        EXPECT_DOUBLE_EQ( 0.0, imu.orientation_covariance[i] );
        EXPECT_DOUBLE_EQ( 0.0, imu.angular_velocity_covariance[i] );
        EXPECT_DOUBLE_EQ( 0.0, imu.linear_acceleration_covariance[i] );
    }

    // timestampSource auto: an unsynced sample takes the host clock.
    EXPECT_EQ( QC_STATUS_OK, h.ReturnImu( &h.imus[0] ) );
    const uint64_t before = HostNowNs();
    h.pDrv->FeedImu( t0 + 6U * MS, 0.5f, 1.0f, false );
    const uint64_t after = HostNowNs();
    ASSERT_EQ( 2U, h.imuEvents.size() );
    EXPECT_LE( before, h.imuEvents[1].timestampNs );
    EXPECT_GE( after, h.imuEvents[1].timestampNs );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.ReturnImu( &h.imus[0] ) );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief livox is the 26 B livox_ros_driver2 PointCloud2 layout: tag, line, absolute ns timestamp
 * @coverage LidarImpl.cpp, SetLayout and AppendPoints livox branch
 */
TEST( NodeLidar, LivoxLayout )
{
    LidarHarness h( 2U, 16U, 26U );
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.pointFormat", "livox" );
    dt.Set<std::string>( "static.timestampSource", "sensor" );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    const uint64_t t0 = 5000U * MS;
    h.pDrv->Feed( t0, { Pt( 1, 2, 3, 40, 0U, 0U, 0x10U ), Pt( 4, 5, 6, 50, 1000U, 3U, 0x01U ) } );
    h.pDrv->Feed( t0 + 20U * MS, { Pt( 7, 8, 9, 60, 500U, 1U, 0U ) } );
    h.pDrv->Feed( t0 + 100U * MS, {} );
    ASSERT_EQ( 1U, h.frames.size() );

    const ReceivedFrame &f = h.frames[0];
    ASSERT_EQ( 3U, f.width );
    EXPECT_EQ( 26U, f.pointStep );
    EXPECT_EQ( 78U, f.rowStep );
    const std::vector<std::string> names = { "x",   "y",    "z",        "intensity",
                                             "tag", "line", "timestamp" };
    const std::vector<uint32_t> offsets = { 0U, 4U, 8U, 12U, 16U, 17U, 18U };
    EXPECT_EQ( names, f.fieldNames );
    EXPECT_EQ( offsets, f.fieldOffsets );

    EXPECT_FLOAT_EQ( 4.0f, f.Float( 1, 0 ) );
    EXPECT_FLOAT_EQ( 50.0f, f.Float( 1, 12 ) );
    EXPECT_EQ( 0x10U, f.U8( 0, 16 ) );
    EXPECT_EQ( 0x01U, f.U8( 1, 16 ) );
    EXPECT_EQ( 0U, f.U8( 0, 17 ) );
    EXPECT_EQ( 3U, f.U8( 1, 17 ) );
    EXPECT_EQ( 1U, f.U8( 2, 17 ) );
    EXPECT_DOUBLE_EQ( static_cast<double>( t0 ), f.F64( 0, 18 ) );
    EXPECT_DOUBLE_EQ( static_cast<double>( t0 + 1000U ), f.F64( 1, 18 ) );
    EXPECT_DOUBLE_EQ( static_cast<double>( t0 + 20U * MS + 500U ), f.F64( 2, 18 ) );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief livox_custom gives a CustomMsgDescriptor_t with the data of
 *        livox_ros_driver2::msg::CustomMsg (xfer_format 1): 20 B CustomPoint_t points
 * @coverage LidarImpl.cpp, SetLayout, OpenFrame, AppendPoints, CloseFrameLocked livox_custom
 */
TEST( NodeLidar, LivoxCustomLayout )
{
    LidarHarness h( 2U, 16U, 20U );
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.pointFormat", "livox_custom" );
    dt.Set<std::string>( "static.timestampSource", "sensor" );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    const uint64_t t0 = 5000U * MS;
    h.pDrv->Feed( t0, { Pt( 1, 2, 3, 40, 0U, 0U, 0x10U ), Pt( 4, 5, 6, 300, 1000U, 3U, 0x01U ) } );
    h.pDrv->Feed( t0 + 20U * MS, { Pt( 7, 8, 9, -1, 500U, 1U, 0U ) } );
    h.pDrv->Feed( t0 + 100U * MS, {} );
    ASSERT_EQ( 1U, h.frames.size() );

    const ReceivedFrame &f = h.frames[0];
    ASSERT_TRUE( f.bCustom );
    ASSERT_EQ( 3U, f.width );   // pointNum
    EXPECT_EQ( 3U * sizeof( CustomPoint_t ), f.validSize );
    EXPECT_EQ( t0, f.timestampNs );   // header.stamp
    EXPECT_EQ( t0, f.timebase );      // CustomMsg::timebase, the first point
    EXPECT_EQ( 0U, f.lidarId );
    EXPECT_EQ( "livox_frame", f.frameId );

    EXPECT_EQ( 0U, f.U32( 0, 0 ) );
    EXPECT_EQ( 1000U, f.U32( 1, 0 ) );
    EXPECT_EQ( 20U * MS + 500U, f.U32( 2, 0 ) );
    EXPECT_FLOAT_EQ( 1.0f, f.Float( 0, 4 ) );
    EXPECT_FLOAT_EQ( 5.0f, f.Float( 1, 8 ) );
    EXPECT_FLOAT_EQ( 9.0f, f.Float( 2, 12 ) );
    EXPECT_EQ( 40U, f.U8( 0, 16 ) );
    EXPECT_EQ( 255U, f.U8( 1, 16 ) );   // clamped
    EXPECT_EQ( 0U, f.U8( 2, 16 ) );
    EXPECT_EQ( 0x10U, f.U8( 0, 17 ) );
    EXPECT_EQ( 0x01U, f.U8( 1, 17 ) );
    EXPECT_EQ( 3U, f.U8( 1, 18 ) );
    EXPECT_EQ( 1U, f.U8( 2, 18 ) );
    EXPECT_EQ( 0U, f.U8( 0, 19 ) );   // pad

    // Handed back, the descriptor is reset for the next frame.
    EXPECT_EQ( QC_STATUS_OK, h.Return( f.pBuf ) );
    for ( const HostCloud &c : h.clouds )
    {
        EXPECT_EQ( 0U, c.custom.pointNum );
        EXPECT_EQ( 0U, c.custom.validSize );
    }

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief timestampSource "auto" uses the sensor clock while synced, the host clock otherwise
 * @coverage LidarImpl.cpp, OpenFrame
 */
TEST( NodeLidar, AutoTimestamp )
{
    LidarHarness h;
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.timestampSource", "auto" );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    // Synced: the sensor time is kept.
    h.pDrv->Feed( 1234U * MS, { Pt( 1, 1, 1 ) }, true );
    // Unsynced (a sensor clock counting from power-on): stamped with the host clock.
    uint64_t before = HostNowNs();
    h.pDrv->Feed( 1400U * MS, { Pt( 2, 2, 2 ) }, false );
    uint64_t after = HostNowNs();
    h.pDrv->Feed( 1500U * MS, {}, false );
    ASSERT_EQ( 2U, h.frames.size() );
    EXPECT_EQ( 1234U * MS, h.frames[0].timestampNs );
    EXPECT_LE( before, h.frames[1].timestampNs );
    EXPECT_GE( after, h.frames[1].timestampNs );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief built-in IMU samples are counted while running only
 * @coverage LidarImpl.cpp, OnImu and GetMonitorData
 */
TEST( NodeLidar, ImuSamplesCounted )
{
    LidarHarness h;
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );
    ASSERT_TRUE( static_cast<bool>( h.pDrv->imuCb ) );

    h.pDrv->FeedImu( 0U );   // ready, not running
    EXPECT_EQ( 0U, h.Monitor().imuSamplesReceived );

    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );
    h.pDrv->FeedImu( 5U * MS, 0.1f, 1.0f );
    h.pDrv->FeedImu( 10U * MS, 0.1f, 1.0f );
    EXPECT_EQ( 2U, h.Monitor().imuSamplesReceived );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
    EXPECT_FALSE( static_cast<bool>( h.pDrv->imuCb ) );   // cleared with the driver
}

/**
 * @brief IMU samples are published one per event in an ImuDescriptor_t, as sensor_msgs/Imu
 * @coverage LidarImpl.cpp, OnImu and DeliveryLoop
 */
TEST( NodeLidar, ImuPublished )
{
    LidarHarness h( 2U, 16U, 26U, 2U );
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.timestampSource", "sensor" );
    dt.Set<std::string>( "static.frameId", "lidar_link" );
    SetOutputBuffers( dt, { 0U, 1U }, { h.ImuId( 0 ), h.ImuId( 1 ) } );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );
    h.bAutoReturn = true;

    h.pDrv->FeedImu( 7U * MS, 0.5f, 1.0f );
    h.pDrv->FeedImu( 12U * MS, -0.25f, 0.5f );
    h.pDrv->FeedImu( 17U * MS );   // both buffers came back, so a third one fits
    ASSERT_EQ( 3U, h.imuEvents.size() );
    EXPECT_TRUE( h.frames.empty() );   // IMU events carry no point cloud

    const ImuDescriptor_t &imu = h.imuEvents[0];
    EXPECT_EQ( 7U * MS, imu.timestampNs );
    EXPECT_STREQ( "livox_frame", imu.frameId.CStr() );   // fixed as livox_ros_driver2, not frameId
    EXPECT_DOUBLE_EQ( 0.5, imu.angular_velocity.z );
    EXPECT_DOUBLE_EQ( 0.0, imu.angular_velocity.x );
    EXPECT_DOUBLE_EQ( 1.0, imu.linear_acceleration.z );   // g, as livox_ros_driver2
    EXPECT_DOUBLE_EQ( 1.0, imu.orientation.w );
    EXPECT_DOUBLE_EQ( 0.0, imu.orientation_covariance[0] );   // as livox_ros_driver2
    EXPECT_DOUBLE_EQ( 0.0, imu.angular_velocity_covariance[0] );
    EXPECT_DOUBLE_EQ( 0.0, imu.linear_acceleration_covariance[0] );
    EXPECT_DOUBLE_EQ( -0.25, h.imuEvents[1].angular_velocity.z );
    EXPECT_DOUBLE_EQ( 0.5, h.imuEvents[1].linear_acceleration.z );

    LidarMonitor_t m = h.Monitor();
    EXPECT_EQ( 3U, m.imuSamplesReceived );
    EXPECT_EQ( 3U, m.imuSamplesPublished );
    EXPECT_EQ( 0U, m.imuSamplesDropped );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief imuAccelInG false converts linear_acceleration from g to m/s^2
 * @coverage LidarConfig.cpp imuAccelInG, LidarImpl.cpp OnImu
 */
TEST( NodeLidar, ImuAccelInMetres )
{
    LidarHarness h( 2U, 16U, 26U, 1U );
    DataTree dt = MakeConfig();
    dt.Set<bool>( "static.imuAccelInG", false );
    SetOutputBuffers( dt, { 0U, 1U }, { h.ImuId( 0 ) } );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    h.pDrv->FeedImu( 5U * MS, 0.5f, 1.0f );
    ASSERT_EQ( 1U, h.imuEvents.size() );
    EXPECT_DOUBLE_EQ( 9.80665, h.imuEvents[0].linear_acceleration.z );
    EXPECT_DOUBLE_EQ( 0.5, h.imuEvents[0].angular_velocity.z );   // rad/s either way

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.ReturnImu( &h.imus[0] ) );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief point clouds and IMU samples flow side by side, imuFrameId and host stamps apply
 * @coverage LidarImpl.cpp, OnImu, StampNs and ProcessFrameDescriptor
 */
TEST( NodeLidar, ImuAndPoints )
{
    LidarHarness h( 2U, 16U, 26U, 1U );
    DataTree dt = MakeConfig();
    dt.Set<std::string>( "static.imuFrameId", "imu_link" );
    dt.Set<std::string>( "static.timestampSource", "host" );
    SetOutputBuffers( dt, { 0U, 1U }, { h.ImuId( 0 ) } );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );
    h.bAutoReturn = true;

    uint64_t before = HostNowNs();
    h.pDrv->Feed( 1000U * MS, { Pt( 1, 1, 1 ) } );
    h.pDrv->FeedImu( 1005U * MS );
    h.pDrv->Feed( 1100U * MS, {} );
    uint64_t after = HostNowNs();

    ASSERT_EQ( 1U, h.frames.size() );
    ASSERT_EQ( 1U, h.imuEvents.size() );
    EXPECT_EQ( 1U, h.frames[0].width );
    EXPECT_STREQ( "imu_link", h.imuEvents[0].frameId.CStr() );
    EXPECT_EQ( "livox_frame", h.frames[0].frameId );
    EXPECT_LE( before, h.imuEvents[0].timestampNs );   // timestampSource host
    EXPECT_GE( after, h.imuEvents[0].timestampNs );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief an IMU sample is dropped while the consumer holds every IMU buffer
 * @coverage LidarImpl.cpp, OnImu and ReturnImuLocked
 */
TEST( NodeLidar, ImuBufferHeld )
{
    LidarHarness h( 2U, 16U, 26U, 1U );
    DataTree dt = MakeConfig( { 0U, 1U }, { h.ImuId( 0 ) } );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    h.pDrv->FeedImu( 5U * MS );
    h.pDrv->FeedImu( 10U * MS );   // the only buffer is held
    ASSERT_EQ( 1U, h.imuEvents.size() );
    EXPECT_EQ( &h.imus[0], h.imuEventPtrs[0] );
    EXPECT_EQ( 1U, h.Monitor().imuSamplesDropped );

    EXPECT_EQ( QC_STATUS_OK, h.ReturnImu( &h.imus[0] ) );
    EXPECT_EQ( QC_STATUS_ALREADY, h.ReturnImu( &h.imus[0] ) );
    h.pDrv->FeedImu( 15U * MS );
    EXPECT_EQ( 2U, h.imuEvents.size() );

    // A copy of the descriptor is not the registered buffer.
    ImuDescriptor_t copy( h.imus[0] );
    NodeFrameDescriptor frameDesc( h.imuSlot + 1U );
    (void) frameDesc.SetBuffer( h.imuSlot, copy );
    EXPECT_EQ( QC_STATUS_INVALID_BUF, h.lidar.ProcessFrameDescriptor( frameDesc ) );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.ReturnImu( &h.imus[0] ) );   // still accepted once stopped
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
 * @brief (0,0,0) points are kept by default (as livox_ros_driver2) and dropped when enabled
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
 * @brief A buffer handed back from inside the event callback is reused: with two buffers, one
 *        filled while the callback holds the other, no frame is dropped
 * @coverage LidarImpl.cpp, DeliveryLoop, ProcessFrameDescriptor from the callback
 */
TEST( NodeLidar, ReturnFromCallback )
{
    LidarHarness h( 2U );
    h.bAutoReturn = true;
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig( { 0U, 1U } ) ) );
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

    HostCloud stranger( 26U );
    NodeFrameDescriptor frameDesc( h.pointsSlot + 1U );
    (void) frameDesc.SetBuffer( h.pointsSlot, stranger.desc );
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

// ---------------------------------------------------------------------------
// outputBuffers and globalBufferIdMap
// ---------------------------------------------------------------------------

namespace
{

/** @brief The bufferIdMap of GetOptions(), name to slot. */
std::map<std::string, uint32_t> OptionsBufferIdMap( Lidar &lidar )
{
    std::map<std::string, uint32_t> out;
    std::string options;
    std::string errors;
    DataTree dt;
    std::vector<DataTree> idMap;
    EXPECT_EQ( QC_STATUS_OK, lidar.GetConfigurationIfs().GetOptions( options ) );
    EXPECT_EQ( QC_STATUS_OK, dt.Load( options, errors ) ) << errors;
    EXPECT_EQ( QC_STATUS_OK, dt.Get( "bufferIdMap", idMap ) );
    for ( DataTree &entry : idMap )
    {
        out[entry.Get<std::string>( "name", "" )] = entry.Get<uint32_t>( "id", UINT32_MAX );
    }
    return out;
}

}   // namespace

/**
 * @brief Bad outputBuffers and globalBufferIdMap: the node is not created
 * @coverage LidarConfig.cpp, ParseOutputBuffers and ParseGlobalBufferIdMap
 */
TEST( NodeLidarConfig, BadOutputBuffersAndMap )
{
    std::vector<std::pair<std::string, DataTree>> cases;
    {
        DataTree dt;
        dt.Set<std::string>( "static.name", "lidar0" );
        dt.Set<uint32_t>( "static.id", 0U );
        dt.Set<std::string>( "static.driver", "fake" );
        std::vector<uint32_t> oldIds{ 0U, 1U };
        dt.Set<uint32_t>( "static.bufferIds", oldIds );   // the old key
        cases.emplace_back( "no outputBuffers", dt );
    }
    {
        DataTree dt = MakeConfig();
        std::vector<DataTree> outputs{ OutputBuffersEntry( "points", { 0U, 1U } ) };
        dt.Set( "static.outputBuffers", outputs );
        cases.emplace_back( "unknown output", dt );
    }
    {
        DataTree dt = MakeConfig();
        std::vector<DataTree> outputs{ OutputBuffersEntry( "imu", { 2U } ) };
        dt.Set( "static.outputBuffers", outputs );
        cases.emplace_back( "no lidar output", dt );
    }
    {
        DataTree dt = MakeConfig();
        std::vector<DataTree> outputs{ OutputBuffersEntry( "lidar", { 0U } ),
                                       OutputBuffersEntry( "lidar", { 1U } ) };
        dt.Set( "static.outputBuffers", outputs );
        cases.emplace_back( "lidar twice", dt );
    }
    cases.emplace_back( "a buffer in two outputs", MakeConfig( { 0U, 1U }, { 1U } ) );
    {
        DataTree dt = MakeConfig( { 0U, 1U }, { 2U } );
        SetGlobalBufferIdMap( dt, 1U, 1U );
        cases.emplace_back( "the same slot", dt );
    }
    {
        DataTree dt = MakeConfig();
        SetGlobalBufferIdMap( dt, 0U, QC_NODE_LIDAR_MAX_GLOBAL_BUFFER_ID + 1U );
        cases.emplace_back( "slot too large", dt );
    }
    {
        DataTree dt = MakeConfig();
        std::vector<DataTree> map( 1 );
        map[0].Set<std::string>( "name", "points" );
        map[0].Set<uint32_t>( "id", 2U );
        dt.Set( "static.globalBufferIdMap", map );
        cases.emplace_back( "unknown map name", dt );
    }

    for ( auto &c : cases )
    {
        LidarHarness h( 2U, 16U, 26U, 1U );
        EXPECT_NE( QC_STATUS_OK, h.Initialize( c.second ) ) << c.first;
        EXPECT_EQ( 0, h.pDrv->createCalls ) << c.first;
    }
}

/**
 * @brief Without globalBufferIdMap the outputs are at lidar 0 and imu 1, as GetOptions() says
 * @coverage LidarConfig.cpp, GetOptions bufferIdMap
 */
TEST( NodeLidarConfig, DefaultBufferIdMap )
{
    LidarHarness h( 2U, 16U, 26U, 1U );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig( { 0U, 1U }, { h.ImuId( 0 ) } ) ) );

    std::map<std::string, uint32_t> idMap = OptionsBufferIdMap( h.lidar );
    EXPECT_EQ( 2U, idMap.size() );
    EXPECT_EQ( QC_NODE_LIDAR_POINTS_BUFFER_ID, idMap["lidar"] );
    EXPECT_EQ( QC_NODE_LIDAR_IMU_BUFFER_ID, idMap["imu"] );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief globalBufferIdMap moves both outputs: events and hand backs use the configured slots
 * @coverage LidarImpl.cpp, DeliveryLoop and ProcessFrameDescriptor
 */
TEST( NodeLidar, GlobalBufferIdMap )
{
    LidarHarness h( 2U, 16U, 26U, 1U );
    h.pointsSlot = 3U;
    h.imuSlot = 2U;
    DataTree dt = MakeConfig( { 0U, 1U }, { h.ImuId( 0 ) } );
    SetGlobalBufferIdMap( dt, h.pointsSlot, h.imuSlot );
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) );

    std::map<std::string, uint32_t> idMap = OptionsBufferIdMap( h.lidar );
    EXPECT_EQ( 3U, idMap["lidar"] );
    EXPECT_EQ( 2U, idMap["imu"] );

    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );
    h.pDrv->Feed( 0U, { Pt( 1, 1, 1 ) } );
    h.pDrv->Feed( 100U * MS, {} );
    h.pDrv->FeedImu( 105U * MS );
    ASSERT_EQ( 1U, h.frames.size() );   // found at slot 3 by the harness
    ASSERT_EQ( 1U, h.imuEvents.size() );   // found at slot 2

    // At the default slots the buffers are not recognized.
    PointCloudDescriptor_t *pCloud = nullptr;
    for ( HostCloud &c : h.clouds )
    {
        if ( c.desc.pBuf == h.frames[0].pBuf )
        {
            pCloud = &c.desc;
        }
    }
    ASSERT_NE( nullptr, pCloud );
    {
        NodeFrameDescriptor frameDesc( QC_NODE_LIDAR_IMU_BUFFER_ID + 1U );
        (void) frameDesc.SetBuffer( QC_NODE_LIDAR_POINTS_BUFFER_ID, *pCloud );
        (void) frameDesc.SetBuffer( QC_NODE_LIDAR_IMU_BUFFER_ID, h.imus[0] );
        EXPECT_EQ( QC_STATUS_INVALID_BUF, h.lidar.ProcessFrameDescriptor( frameDesc ) );
    }
    EXPECT_EQ( QC_STATUS_OK, h.Return( h.frames[0].pBuf ) );   // at slot 3
    EXPECT_EQ( QC_STATUS_OK, h.ReturnImu( &h.imus[0] ) );      // at slot 2

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief logLevel is checked; GetOptions() reports the node version
 * @coverage LidarConfig.cpp, ParseLogLevel and GetOptions version
 */
TEST( NodeLidarConfig, LogLevelAndVersion )
{
    {
        LidarHarness h;
        DataTree dt = MakeConfig();
        dt.Set<std::string>( "static.logLevel", "LOUD" );
        EXPECT_EQ( QC_STATUS_BAD_ARGUMENTS, h.Initialize( dt ) );
        EXPECT_EQ( 0, h.pDrv->createCalls );
    }
    for ( const char *level : { "VERBOSE", "DEBUG", "INFO", "WARN", "ERROR" } )
    {
        LidarHarness h;
        DataTree dt = MakeConfig();
        dt.Set<std::string>( "static.logLevel", level );
        ASSERT_EQ( QC_STATUS_OK, h.Initialize( dt ) ) << level;
        EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
    }

    LidarHarness h;
    std::string options;
    std::string errors;
    DataTree dt;
    EXPECT_EQ( QC_STATUS_OK, h.lidar.GetConfigurationIfs().GetOptions( options ) );
    ASSERT_EQ( QC_STATUS_OK, dt.Load( options, errors ) ) << errors;
    EXPECT_EQ( QCNODE_LIDAR_VERSION, dt.Get<uint32_t>( "version", 0U ) );
    EXPECT_EQ( 0x10000U, QCNODE_LIDAR_VERSION );   // 1.0.0
}

// ---------------------------------------------------------------------------
// Delivery thread
// ---------------------------------------------------------------------------

namespace
{

/** @brief Waits up to 5 s for @p cond. */
template <typename Cond>
bool WaitFor( Cond cond )
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds( 5 );
    while ( !cond() && ( std::chrono::steady_clock::now() < deadline ) )
    {
        std::this_thread::sleep_for( std::chrono::milliseconds( 1 ) );
    }
    return cond();
}

}   // namespace

/**
 * @brief A callback that blocks does not hold up the driver thread: the packets keep being
 *        assembled into the other buffers, the frames are queued and delivered in order on
 *        the node's thread once the callback returns
 * @coverage LidarImpl.cpp, EnqueueLocked and DeliveryLoop
 */
TEST( NodeLidarThreading, SlowCallbackDoesNotBlockDriver )
{
    LidarHarness h( 3U );
    h.pDrv->afterFeed = nullptr;   // Feed() returns at once
    std::promise<void> release;
    std::shared_future<void> released = release.get_future().share();
    std::atomic<int> entered{ 0 };
    std::thread::id callbackThread;
    h.onEvent = [&]() {
        callbackThread = std::this_thread::get_id();
        entered++;
        (void) released.wait_for( std::chrono::seconds( 5 ) );
    };
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig( { 0U, 1U, 2U } ) ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    // Frame 0 goes to the callback, which blocks; frame 1 is queued; frame 2 is open.
    h.pDrv->Feed( 0U, { Pt( 1, 1, 1 ) } );
    h.pDrv->Feed( 100U * MS, { Pt( 2, 2, 2 ), Pt( 2, 2, 2 ) } );
    ASSERT_TRUE( WaitFor( [&]() { return 1 == entered.load(); } ) );
    h.pDrv->Feed( 200U * MS, { Pt( 3, 3, 3 ) } );
    LidarMonitor_t m = h.Monitor();
    EXPECT_EQ( 3U, m.packetsReceived );   // every Feed() returned while the callback blocked
    EXPECT_EQ( 2U, m.eventsQueued );      // frame 0 in the callback, frame 1 queued
    EXPECT_EQ( 0U, m.framesDropped );

    release.set_value();
    h.WaitDelivered();
    ASSERT_EQ( 2U, h.frames.size() );
    EXPECT_EQ( 1U, h.frames[0].width );   // in order
    EXPECT_EQ( 2U, h.frames[1].width );
    EXPECT_NE( std::this_thread::get_id(), callbackThread );   // not on the driver thread

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief Stop() waits for the callback in progress and drops the events not delivered yet:
 *        no callback runs once it returns, the dropped frame's buffer is free again
 * @coverage LidarImpl.cpp, StopDelivery and DropEventLocked
 */
TEST( NodeLidarThreading, NoCallbackAfterStop )
{
    LidarHarness h( 3U );
    h.pDrv->afterFeed = nullptr;
    std::atomic<bool> bInCallback{ false };
    std::atomic<int> calls{ 0 };
    h.onEvent = [&]() {
        bInCallback = true;
        calls++;
        std::this_thread::sleep_for( std::chrono::milliseconds( 300 ) );
        bInCallback = false;
    };
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig( { 0U, 1U, 2U } ) ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    // Frame 0 (buffer 0) in the callback, frame 1 (buffer 1) queued, frame 2 (buffer 2) open.
    h.pDrv->Feed( 0U, { Pt( 1, 1, 1 ) } );
    h.pDrv->Feed( 100U * MS, { Pt( 2, 2, 2 ) } );
    h.pDrv->Feed( 200U * MS, { Pt( 3, 3, 3 ) } );
    ASSERT_TRUE( WaitFor( [&]() { return 1 == calls.load(); } ) );

    EXPECT_EQ( QC_STATUS_OK, h.lidar.Stop() );
    EXPECT_FALSE( bInCallback.load() );
    std::this_thread::sleep_for( std::chrono::milliseconds( 50 ) );
    EXPECT_EQ( 1, calls.load() );
    ASSERT_EQ( 1U, h.frames.size() );
    EXPECT_EQ( h.clouds[0].desc.pBuf, h.frames[0].pBuf );

    LidarMonitor_t m = h.Monitor();
    EXPECT_EQ( 1U, m.framesPublished );
    EXPECT_EQ( 1U, m.framesDropped );   // frame 1, never delivered
    EXPECT_EQ( 0U, m.eventsQueued );

    EXPECT_EQ( QC_STATUS_OK, h.Return( h.frames[0].pBuf ) );           // still accepted
    EXPECT_EQ( QC_STATUS_ALREADY, h.Return( h.clouds[1].desc.pBuf ) );   // freed by Stop()
    EXPECT_EQ( QC_STATUS_OK, h.lidar.DeInitialize() );
}

/**
 * @brief Initialize(), Start(), Stop() and DeInitialize() from the callback
 * @expected QC_STATUS_BAD_STATE, the node keeps running
 * @coverage Lidar.cpp, InCallback guard
 */
TEST( NodeLidarThreading, LifecycleFromCallback )
{
    LidarHarness h;
    std::vector<QCStatus_e> results;
    h.onEvent = [&]() {
        if ( results.empty() )
        {
            QCNodeInit_t init;
            init.config = MakeConfig().Dump();
            results.push_back( h.lidar.Initialize( init ) );
            results.push_back( h.lidar.Start() );
            results.push_back( h.lidar.Stop() );
            results.push_back( h.lidar.DeInitialize() );
        }
    };
    ASSERT_EQ( QC_STATUS_OK, h.Initialize( MakeConfig() ) );
    ASSERT_EQ( QC_STATUS_OK, h.lidar.Start() );

    h.pDrv->Feed( 0U, { Pt( 1, 1, 1 ) } );
    h.pDrv->Feed( 100U * MS, {} );
    ASSERT_EQ( 1U, h.frames.size() );
    ASSERT_EQ( 4U, results.size() );
    for ( QCStatus_e status : results )
    {
        EXPECT_EQ( QC_STATUS_BAD_STATE, status );
    }
    EXPECT_EQ( QC_OBJECT_STATE_RUNNING, h.lidar.GetState() );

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
