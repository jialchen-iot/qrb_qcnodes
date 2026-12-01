// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file SampleRobotBase.cpp
 * @brief Sample for the RobotBase QCNode, runnable with QCNodeSampleApp (-t RobotBase).
 *
 * The sample creates the RobotBase node through QCNodeFactory with the driver given by driver /
 * driver_config, and counts every state update of the node. It allocates buffer_depth buffers for
 * each output of the node: odom, tf and battery_state itself, the driver outputs through
 * RobotBaseDriverIfs::CreateExtraOutputBuffers(), as it does not know their types. Every
 * print_interval updates it prints the odometry, the battery, and the name and slot of every
 * driver output.
 *
 * With cmd_vel_topic, it takes every velocity command (a RobotBaseFrameRef_t holding a
 * TwistDescriptor_t) another sample publishes there and passes it to the node. Without, it sends
 * the constant command linear_x / linear_y / angular_z every 1 / cmd_rate second, or none when
 * they are all 0.
 *
 * It publishes every output on <output>_topic, for odom, tf, battery_state or any driver output
 * name, as a RobotBaseFrameRef_t, for another sample to consume. The default topics are
 * /base/cmd_vel, /base/odom, /base/tf, /base/battery_state and, for agilex_ranger,
 * /base/system_state, /base/motion_state and /base/actuator_state; set <output>_topic to change
 * one, or to the empty string to turn it off. With no copy: the message
 * holds the frame buffer of the node through a std::shared_ptr, whose deleter returns the frame
 * buffer to the node once the sample and every subscriber are done with it (see qcnode
 * docs/sample-buffer-life-cycle-management.md). A slow subscriber holds frame buffers; once it
 * holds them all, the node skips reports (monitoring noBufferCount) and the sample says so.
 *
 * Attributes:
 *   driver         : (optional) driver.type, default agilex_ranger
 *   driver_config  : (optional) the driver object as JSON, or @file to read it from a file,
 *                    default {"port_name":"can0","robot_model":"ranger_mini_v3"}. It replaces the
 *                    default as a whole: give every driver parameter you need. driver, if given,
 *                    overrides its type.
 *   odom_frame, base_frame, update_rate, publish_odom_tf, stamp_clock, cmd_vel_timeout_ms:
 *                    (optional) the node parameters, see QC/Node/RobotBase.hpp
 *   buffer_depth   : (optional) buffers of each output, that is how many state updates can be
 *                    held at once by the sample and its subscribers, default 4
 *   log_level      : (optional) node log level: VERBOSE, DEBUG, INFO, WARN, ERROR (default)
 *   cmd_vel_topic  : (optional) the topic of the velocity commands to pass to the node, default
 *                    /base/cmd_vel; empty to take none (the constant command is sent instead)
 *   linear_x       : (optional) constant command linear.x in m/s, default 0
 *   linear_y       : (optional) constant command linear.y in m/s, default 0
 *   angular_z      : (optional) constant command angular.z in rad/s, default 0
 *   cmd_rate       : (optional) constant command rate in Hz, default 20
 *   print_interval : (optional) print every that many updates, 0 for never, default 50
 *   <output>_topic : (optional) the topic to publish an output on, empty for none, see above
 */

#include "QC/Node/RobotBase.hpp"
#include "QC/sample/BufferManager.hpp"
#include "QC/sample/DataBroker.hpp"
#include "QC/sample/SampleIF.hpp"
#include "QRB/Memory/Geometry/TFMessageDescriptor.hpp"
#include "QRB/Memory/Geometry/TwistDescriptor.hpp"
#include "QRB/Memory/Navigation/OdometryDescriptor.hpp"
#include "QRB/Memory/Sensor/BatteryStateDescriptor.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>

namespace QC
{
namespace sample
{

using namespace QC::Node;

/**
 * @brief What the sample receives from and publishes to other samples over the DataBroker: one
 *        descriptor. A velocity command owns its descriptor; an output refers to a buffer of a
 *        frame buffer of the node, kept from reuse by @p hold until the last reference goes.
 */
class RobotBaseFrame
{
public:
    explicit RobotBaseFrame( std::unique_ptr<Memory::QCBufferDescriptorBase_t> descriptor )
        : m_owned( std::move( descriptor ) ),
          m_pDescriptor( m_owned.get() )
    {}
    RobotBaseFrame( Memory::QCBufferDescriptorBase_t &descriptor, std::shared_ptr<void> hold )
        : m_pDescriptor( &descriptor ),
          m_hold( std::move( hold ) )
    {}
    Memory::QCBufferDescriptorBase_t &Descriptor() { return *m_pDescriptor; }

private:
    std::unique_ptr<Memory::QCBufferDescriptorBase_t> m_owned;
    Memory::QCBufferDescriptorBase_t *m_pDescriptor;
    std::shared_ptr<void> m_hold;
};
typedef std::shared_ptr<RobotBaseFrame> RobotBaseFrameRef_t;

class SampleRobotBase : public SampleIF
{
public:
    SampleRobotBase() = default;
    ~SampleRobotBase() = default;

    QCStatus_e Init( std::string name, SampleConfig_t &config ) override;
    QCStatus_e Start() override;
    QCStatus_e Stop() override;
    QCStatus_e Deinit() override;

private:
    /** @brief An output published on a topic. */
    typedef struct
    {
        std::string name;
        uint32_t bufferId;
        std::unique_ptr<DataPublisher<RobotBaseFrameRef_t>> pub;
    } OutputTopic_t;

    /**
     * @brief The buffers of one frame buffer, owned by the sample. The transforms of tf are in a
     *        DMA buffer, as a TFMessageDescriptor_t is meant to be, so that it can be shared with
     *        another process; the others hold their values in the descriptor.
     */
    typedef struct
    {
        QRB::Memory::OdometryDescriptor_t odom;
        QRB::Memory::TFMessageDescriptor_t tf;
        QRB::Memory::BatteryStateDescriptor_t battery;
        std::vector<std::unique_ptr<Memory::QCBufferDescriptorBase_t>> extras;
    } FrameBuffer_t;

    /**
     * @brief The frame buffers and the node they return to, shared with every message that holds
     *        a frame buffer: a subscriber may let go after Deinit(), when there is no node to
     *        return to, and the buffers must outlive it.
     */
    struct Pool_t
    {
        std::mutex mutex;
        QCNodeIfs *pNode = nullptr;   // null once deinitialized
        std::vector<std::unique_ptr<FrameBuffer_t>> frames;
        std::atomic<uint64_t> errors{ 0 };
        std::unique_ptr<QC::sample::BufferManager> bufferManager;   // allocated the tf DMA buffers

        ~Pool_t()
        {
            // Last holder gone: free the tf DMA buffers.
            for ( std::unique_ptr<FrameBuffer_t> &fb : frames )
            {
                if ( ( nullptr != bufferManager ) && ( nullptr != fb->tf.pBuf ) )
                {
                    (void) bufferManager->Free( fb->tf );
                }
            }
        }
    };

    QCStatus_e MakeNodeConfig( SampleConfig_t &config, std::string &nodeConfig );
    QCStatus_e CreateOutputBuffers( DataTree &outputBuffers );
    void OnEvent( const QCNodeEventInfo_t &info );
    static void ReturnFrameBuffer( Pool_t &pool, Memory::QCBufferDescriptorBase_t *pOdom );
    void PrintState( QCFrameDescriptorNodeIfs &frameDesc );
    QCStatus_e SendCmdVel( QRB::Memory::TwistDescriptor_t &cmdVel );
    void ThreadMain();

private:
    std::unique_ptr<QCNodeIfs> m_node;
    std::thread m_thread;
    std::atomic<bool> m_stop{ false };

    std::string m_cmdVelTopic;
    DataSubscriber<RobotBaseFrameRef_t> m_cmdVelSub;
    QRB::Memory::Twist_t m_constantCmd;
    uint32_t m_cmdRate = 20;
    uint32_t m_printInterval = 50;
    std::vector<OutputTopic_t> m_topics;

    // The frame buffers of the node, owned by the sample, and the list of their buffers in
    // QCNodeInit_t::buffers, output by output.
    std::string m_driverType;
    std::vector<std::string> m_extraNames;
    bool m_bTf = false;
    uint32_t m_bufferDepth = 4;
    std::shared_ptr<Pool_t> m_pool = std::make_shared<Pool_t>();
    std::vector<std::reference_wrapper<Memory::QCBufferDescriptorBase_t>> m_buffers;

    std::atomic<uint64_t> m_updates{ 0 };
    std::atomic<uint64_t> m_errors{ 0 };
};

QCStatus_e SampleRobotBase::MakeNodeConfig( SampleConfig_t &config, std::string &nodeConfig )
{
    std::string driverJson = Get( config, "driver_config",
                                  R"({"port_name":"can0","robot_model":"ranger_mini_v3"})" );
    if ( ( false == driverJson.empty() ) && ( '@' == driverJson[0] ) )
    {
        std::ifstream in( driverJson.substr( 1 ) );
        if ( !in )
        {
            QC_ERROR( "cannot read driver_config %s", driverJson.c_str() + 1 );
            return QC_STATUS_BAD_ARGUMENTS;
        }
        std::ostringstream text;
        text << in.rdbuf();
        driverJson = text.str();
    }

    DataTree driver;
    std::string errors;
    if ( QC_STATUS_OK != driver.Load( driverJson, errors ) )
    {
        QC_ERROR( "driver_config is not a JSON object: %s", errors.c_str() );
        return QC_STATUS_BAD_ARGUMENTS;
    }
    std::string type = Get( config, "driver", "" );
    if ( false == type.empty() )
    {
        driver.Set<std::string>( "type", type );
    }
    else if ( false == driver.Exists( "type" ) )
    {
        driver.Set<std::string>( "type", "agilex_ranger" );
    }

    DataTree dt;
    dt.Set<std::string>( "static.name", m_name );
    dt.Set<std::string>( "static.logLevel", Get( config, "log_level", "ERROR" ) );
    dt.Set<uint32_t>( "static.id", m_nodeId.id );
    dt.Set<std::string>( "static.odom_frame", Get( config, "odom_frame", "odom" ) );
    dt.Set<std::string>( "static.base_frame", Get( config, "base_frame", "base_link" ) );
    dt.Set<uint32_t>( "static.update_rate", Get( config, "update_rate", (uint32_t) 50 ) );
    dt.Set<bool>( "static.publish_odom_tf", Get( config, "publish_odom_tf", false ) );
    dt.Set<std::string>( "static.stamp_clock", Get( config, "stamp_clock", "realtime" ) );
    dt.Set<uint32_t>( "static.cmd_vel_timeout_ms",
                      Get( config, "cmd_vel_timeout_ms", (uint32_t) 0 ) );
    // A JSON object, so that the driver parameters keep their types.
    dt.Set( "static.driver", driver );
    m_driverType = driver.Get<std::string>( "type", "" );
    m_bTf = Get( config, "publish_odom_tf", false );
    m_bufferDepth = Get( config, "buffer_depth", (uint32_t) 4 );
    if ( ( 0 == m_bufferDepth ) || ( m_bufferDepth > QCNODE_ROBOT_BASE_MAX_FRAME_BUFFERS ) )
    {
        QC_ERROR( "buffer_depth must be in [1, %u]", QCNODE_ROBOT_BASE_MAX_FRAME_BUFFERS );
        return QC_STATUS_BAD_ARGUMENTS;
    }
    DataTree outputBuffers;
    QCStatus_e ret = CreateOutputBuffers( outputBuffers );
    if ( QC_STATUS_OK == ret )
    {
        std::vector<DataTree> list;
        (void) outputBuffers.Get( "list", list );
        dt.Set( "static.outputBuffers", list );
        nodeConfig = dt.Dump();
    }
    return ret;
}

/**
 * Allocate the frame buffers: the common outputs here, the driver ones through the driver; and
 * write their outputBuffers into @p outputBuffers, as "list".
 */
QCStatus_e SampleRobotBase::CreateOutputBuffers( DataTree &outputBuffers )
{
    std::unique_ptr<RobotBaseDriverIfs> driver = CreateRobotBaseDriver( m_driverType );
    if ( nullptr == driver )
    {
        std::string types;
        for ( const std::string &type : GetRobotBaseDriverTypes() )
        {
            types += ( types.empty() ? "" : ", " ) + type;
        }
        QC_ERROR( "unknown driver %s, drivers built in: %s", m_driverType.c_str(),
                  types.empty() ? "none" : types.c_str() );
        return QC_STATUS_BAD_ARGUMENTS;
    }
    m_extraNames = driver->GetExtraOutputNames();

    std::vector<std::unique_ptr<FrameBuffer_t>> &frames = m_pool->frames;
    frames.clear();
    if ( m_bTf )
    {
        m_pool->bufferManager = std::make_unique<QC::sample::BufferManager>( m_nodeId );
    }
    for ( uint32_t k = 0; k < m_bufferDepth; k++ )
    {
        std::unique_ptr<FrameBuffer_t> fb = std::make_unique<FrameBuffer_t>();
        (void) fb->odom.name.Assign( "odom" );
        (void) fb->tf.name.Assign( "tf" );
        (void) fb->battery.name.Assign( "battery_state" );
        if ( m_bTf )
        {
            // The DMA buffer of the transforms: room for one, which the node fills.
            QRB::Memory::TFMessageProps_t props( 1 );
            QCStatus_e status = m_pool->bufferManager->Allocate( props, fb->tf );
            if ( QC_STATUS_OK != status )
            {
                QC_ERROR( "failed to allocate the tf DMA buffer: %d", status );
                return status;
            }
        }
        fb->extras = driver->CreateExtraOutputBuffers();
        if ( fb->extras.size() != m_extraNames.size() )
        {
            QC_ERROR( "driver %s created %zu buffers for %zu outputs", m_driverType.c_str(),
                      fb->extras.size(), m_extraNames.size() );
            return QC_STATUS_FAIL;
        }
        for ( size_t i = 0; i < m_extraNames.size(); i++ )
        {
            // Named after the output, so that <output>_topic finds it in the frames.
            (void) fb->extras[i]->name.Assign( m_extraNames[i].c_str() );
        }
        frames.push_back( std::move( fb ) );
    }

    // QCNodeInit_t::buffers, output by output, and outputBuffers to match.
    m_buffers.clear();
    std::vector<DataTree> list;
    auto add = [&]( const std::string &name,
                    std::function<Memory::QCBufferDescriptorBase_t &( FrameBuffer_t & )> get ) {
        std::vector<uint32_t> ids;
        for ( std::unique_ptr<FrameBuffer_t> &fb : frames )
        {
            ids.push_back( static_cast<uint32_t>( m_buffers.size() ) );
            m_buffers.push_back( get( *fb ) );
        }
        DataTree entry;
        entry.Set<std::string>( "name", name );
        entry.Set<uint32_t>( "bufferIds", ids );
        list.push_back( entry );
    };
    add( "odom",
         []( FrameBuffer_t &fb ) -> Memory::QCBufferDescriptorBase_t & { return fb.odom; } );
    if ( m_bTf )
    {
        add( "tf",
             []( FrameBuffer_t &fb ) -> Memory::QCBufferDescriptorBase_t & { return fb.tf; } );
    }
    add( "battery_state",
         []( FrameBuffer_t &fb ) -> Memory::QCBufferDescriptorBase_t & { return fb.battery; } );
    for ( size_t i = 0; i < m_extraNames.size(); i++ )
    {
        add( m_extraNames[i], [i]( FrameBuffer_t &fb ) -> Memory::QCBufferDescriptorBase_t & {
            return *fb.extras[i];
        } );
    }
    outputBuffers.Set( "list", list );
    return QC_STATUS_OK;
}

QCStatus_e SampleRobotBase::Init( std::string name, SampleConfig_t &config )
{
    QCStatus_e ret = SampleIF::Init( name, QC_NODE_TYPE_ROBOT_BASE );
    std::string nodeConfig;

    if ( QC_STATUS_OK == ret )
    {
        m_cmdVelTopic = Get( config, "cmd_vel_topic", "/base/cmd_vel" );
        m_constantCmd.linear.x = Get( config, "linear_x", 0.0f );
        m_constantCmd.linear.y = Get( config, "linear_y", 0.0f );
        m_constantCmd.angular.z = Get( config, "angular_z", 0.0f );
        m_cmdRate = Get( config, "cmd_rate", (uint32_t) 20 );
        m_printInterval = Get( config, "print_interval", (uint32_t) 50 );
        if ( 0 == m_cmdRate )
        {
            QC_ERROR( "cmd_rate must not be 0" );
            ret = QC_STATUS_BAD_ARGUMENTS;
        }
    }

    if ( QC_STATUS_OK == ret )
    {
        ret = MakeNodeConfig( config, nodeConfig );
    }

    if ( ( QC_STATUS_OK == ret ) && !m_cmdVelTopic.empty() )
    {
        // FIFO: a velocity command is not dropped for a newer one.
        ret = m_cmdVelSub.Init( name, m_cmdVelTopic, 5, false );
    }

    if ( QC_STATUS_OK == ret )
    {
        ret = QCNodeFactory::CreateNode( QC_NODE_TYPE_ROBOT_BASE, m_node );
        if ( QC_STATUS_OK != ret )
        {
            QC_ERROR( "failed to create the RobotBase node: %d", ret );
        }
    }

    if ( QC_STATUS_OK == ret )
    {
        QCNodeInit_t nodeInit;
        nodeInit.config = nodeConfig;
        nodeInit.callback = [this]( const QCNodeEventInfo_t &info ) { OnEvent( info ); };
        nodeInit.buffers = m_buffers;
        {
            std::lock_guard<std::mutex> lock( m_pool->mutex );
            m_pool->pNode = m_node.get();
        }
        ret = m_node->Initialize( nodeInit );
        if ( QC_STATUS_OK != ret )
        {
            // BAD_ARGUMENTS: a bad configuration or driver type; NO_RESOURCE: the driver cannot
            // reach the robot. The node logs the details to the system log.
            std::string types;
            for ( const std::string &type : GetRobotBaseDriverTypes() )
            {
                types += ( types.empty() ? "" : ", " ) + type;
            }
            QC_ERROR( "Initialize failed: %d with %s, drivers built in: %s", ret,
                      nodeConfig.c_str(), types.empty() ? "none" : types.c_str() );
        }
    }

    if ( QC_STATUS_OK == ret )
    {
        // The topic of every output: the default, or what the configuration says, none if empty.
        // The slots are read back from the first frame, by the descriptor names.
        std::map<std::string, std::string> topics = {
                { "odom", "/base/odom" },
                { "tf", "/base/tf" },
                { "battery_state", "/base/battery_state" },
        };
        for ( const std::string &extra : m_extraNames )
        {
            topics[extra] = "/base/" + extra;
        }
        const std::string suffix = "_topic";
        for ( const auto &entry : config )
        {
            const std::string &key = entry.first;
            if ( ( key != "cmd_vel_topic" ) && ( key.size() > suffix.size() ) &&
                 ( 0 == key.compare( key.size() - suffix.size(), suffix.size(), suffix ) ) )
            {
                topics[key.substr( 0, key.size() - suffix.size() )] = entry.second;
            }
        }
        for ( const auto &entry : topics )
        {
            // tf is an output only with publish_odom_tf: its default topic is not an error.
            bool bDefault = ( 0 == config.count( entry.first + suffix ) );
            if ( entry.second.empty() || ( bDefault && ( "tf" == entry.first ) && !m_bTf ) )
            {
                continue;
            }
            OutputTopic_t topic;
            topic.name = entry.first;
            topic.bufferId = UINT32_MAX;
            topic.pub = std::make_unique<DataPublisher<RobotBaseFrameRef_t>>();
            ret = topic.pub->Init( name, entry.second );
            if ( QC_STATUS_OK != ret )
            {
                break;
            }
            m_topics.push_back( std::move( topic ) );
        }
    }

    return ret;
}

void SampleRobotBase::OnEvent( const QCNodeEventInfo_t &info )
{
    if ( QC_STATUS_OK != info.status )
    {
        m_errors++;
        return;
    }

    // The frame buffer is the sample's from here: hold it while the sample or any subscriber
    // uses it, and return it to the node after, by its odom buffer, once the last one lets go.
    // No copy of any output.
    Memory::QCBufferDescriptorBase_t *pOdom = &info.frameDesc.GetBuffer( ROBOT_BASE_BUFFER_ODOM );
    std::shared_ptr<Pool_t> pool = m_pool;
    std::shared_ptr<void> hold( pOdom, [pool]( void *p ) {
        ReturnFrameBuffer( *pool, static_cast<Memory::QCBufferDescriptorBase_t *>( p ) );
    } );

    uint64_t updates = ++m_updates;
    for ( OutputTopic_t &topic : m_topics )
    {
        // Find the output by its descriptor name, once.
        for ( uint32_t id = 0; ( UINT32_MAX == topic.bufferId ) && ( id < 256 ); id++ )
        {
            Memory::QCBufferDescriptorBase_t &desc = info.frameDesc.GetBuffer( id );
            if ( ( QC_BUFFER_TYPE_MAX != desc.type ) && ( topic.name == desc.name.CStr() ) )
            {
                topic.bufferId = id;
            }
        }
        if ( UINT32_MAX != topic.bufferId )
        {
            RobotBaseFrameRef_t frame = std::make_shared<RobotBaseFrame>(
                    info.frameDesc.GetBuffer( topic.bufferId ), hold );
            (void) topic.pub->Publish( frame );
        }
    }
    if ( ( 0 != m_printInterval ) && ( 0 == ( updates % m_printInterval ) ) )
    {
        PrintState( info.frameDesc );
    }
}

void SampleRobotBase::ReturnFrameBuffer( Pool_t &pool, Memory::QCBufferDescriptorBase_t *pOdom )
{
    std::lock_guard<std::mutex> lock( pool.mutex );
    if ( nullptr != pool.pNode )   // else deinitialized: the node took it back already
    {
        NodeFrameDescriptor frameDesc( ROBOT_BASE_BUFFER_ODOM + 1 );
        (void) frameDesc.SetBuffer( ROBOT_BASE_BUFFER_ODOM, *pOdom );
        if ( QC_STATUS_OK != pool.pNode->ProcessFrameDescriptor( frameDesc ) )
        {
            pool.errors++;
        }
    }
}

void SampleRobotBase::PrintState( QCFrameDescriptorNodeIfs &frameDesc )
{
    auto *pOdom = dynamic_cast<QRB::Memory::OdometryDescriptor_t *>(
            &frameDesc.GetBuffer( ROBOT_BASE_BUFFER_ODOM ) );
    if ( nullptr == pOdom )
    {
        return;
    }
    const QRB::Memory::Pose_t &pose = pOdom->poseWithCovariance.pose;
    const QRB::Memory::Twist_t &twist = pOdom->twistWithCovariance.twist;
    double yaw = 2.0 * std::atan2( pose.orientation.z, pose.orientation.w );

    // One line, logged once: the logger adds the line break and logs per call.
    char line[256];
    int len = snprintf( line, sizeof( line ),
                        "update %llu, odom (%.3f, %.3f, %.3f rad), twist (%.3f, %.3f, %.3f)",
                        (unsigned long long) m_updates.load(), pose.position.x, pose.position.y,
                        yaw, twist.linear.x, twist.linear.y, twist.angular.z );

    auto *pBattery = dynamic_cast<QRB::Memory::BatteryStateDescriptor_t *>(
            &frameDesc.GetBuffer( ROBOT_BASE_BUFFER_BATTERY_STATE ) );
    if ( ( nullptr != pBattery ) && ( len > 0 ) && ( static_cast<size_t>( len ) < sizeof( line ) ) )
    {
        len += snprintf( line + len, sizeof( line ) - len, ", battery %.2f V %.0f%%",
                         pBattery->state.voltage, pBattery->state.percentage );
    }

    // The driver outputs, by name, from the first driver id on.
    for ( uint32_t id = ROBOT_BASE_BUFFER_COMMON_MAX;
          ( id < 256 ) && ( len > 0 ) && ( static_cast<size_t>( len ) < sizeof( line ) ); id++ )
    {
        Memory::QCBufferDescriptorBase_t &desc = frameDesc.GetBuffer( id );
        if ( QC_BUFFER_TYPE_MAX == desc.type )
        {
            break;
        }
        len += snprintf( line + len, sizeof( line ) - len, ", %s@%u", desc.name.CStr(), id );
    }
    QC_INFO( "%s", line );
}

QCStatus_e SampleRobotBase::SendCmdVel( QRB::Memory::TwistDescriptor_t &cmdVel )
{
    NodeFrameDescriptor frameDesc( ROBOT_BASE_BUFFER_CMD_VEL + 1 );
    (void) frameDesc.SetBuffer( ROBOT_BASE_BUFFER_CMD_VEL, cmdVel );
    QCStatus_e ret = m_node->ProcessFrameDescriptor( frameDesc );
    if ( QC_STATUS_OK != ret )
    {
        m_errors++;
        QC_ERROR( "ProcessFrameDescriptor failed: %d", ret );
    }
    return ret;
}

void SampleRobotBase::ThreadMain()
{
    if ( !m_cmdVelTopic.empty() )
    {
        while ( false == m_stop )
        {
            RobotBaseFrameRef_t frame;
            if ( QC_STATUS_OK == m_cmdVelSub.Receive( frame, 100 ) )
            {
                auto *pCmdVel =
                        dynamic_cast<QRB::Memory::TwistDescriptor_t *>( &frame->Descriptor() );
                if ( nullptr != pCmdVel )
                {
                    (void) SendCmdVel( *pCmdVel );
                }
            }
        }
    }
    else if ( ( 0.0 != m_constantCmd.linear.x ) || ( 0.0 != m_constantCmd.linear.y ) ||
              ( 0.0 != m_constantCmd.angular.z ) )
    {
        QRB::Memory::TwistDescriptor_t cmdVel;
        cmdVel.twist = m_constantCmd;
        const auto period = std::chrono::nanoseconds( 1000000000ULL / m_cmdRate );
        auto next = std::chrono::steady_clock::now();
        while ( false == m_stop )
        {
            (void) SendCmdVel( cmdVel );
            next += period;
            std::this_thread::sleep_until( next );
        }
    }
}

QCStatus_e SampleRobotBase::Start()
{
    QCStatus_e ret = m_node->Start();

    if ( QC_STATUS_OK == ret )
    {
        m_stop = false;
        m_thread = std::thread( &SampleRobotBase::ThreadMain, this );
    }
    else
    {
        QC_ERROR( "failed to start the RobotBase node: %d", ret );
    }

    return ret;
}

QCStatus_e SampleRobotBase::Stop()
{
    m_stop = true;
    if ( m_thread.joinable() )
    {
        m_thread.join();
    }

    QCStatus_e ret = m_node->Stop();
    if ( QC_STATUS_OK == ret )
    {
        RobotBaseMonitor_t monitor{};
        uint32_t size = sizeof( monitor );
        if ( QC_STATUS_OK == m_node->GetMonitoringIfs().Place( &monitor, size ) )
        {
            QC_INFO( "%llu updates, %llu velocity commands, %llu timeouts, %llu overruns, "
                     "%llu without a free frame buffer, %llu errors",
                     (unsigned long long) monitor.updateCount,
                     (unsigned long long) monitor.cmdVelCount,
                     (unsigned long long) monitor.cmdVelTimeouts,
                     (unsigned long long) monitor.overrunCount,
                     (unsigned long long) monitor.noBufferCount,
                     (unsigned long long) ( m_errors.load() + m_pool->errors.load() ) );
        }
        if ( ( 0 != m_errors ) || ( 0 != m_pool->errors ) )
        {
            ret = QC_STATUS_FAIL;
        }
    }
    else
    {
        QC_ERROR( "failed to stop the RobotBase node: %d", ret );
    }

    return ret;
}

QCStatus_e SampleRobotBase::Deinit()
{
    QCStatus_e ret;
    {
        // No return in flight, and none after: DeInitialize() takes back the frame buffers still
        // held. The buffers themselves live on in the pool until the last holder lets go.
        std::lock_guard<std::mutex> lock( m_pool->mutex );
        ret = m_node->DeInitialize();
        m_pool->pNode = nullptr;
    }
    m_node.reset();
    m_buffers.clear();
    m_pool = std::make_shared<Pool_t>();
    return ret;
}

REGISTER_SAMPLE( RobotBase, SampleRobotBase );

}   // namespace sample
}   // namespace QC
