// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "QC/Node/RobotBase.hpp"
#include "QRB/Memory/Common/Types.hpp"
#include "RobotBaseImpl.hpp"

#include <set>

namespace QC
{
namespace Node
{

namespace
{

constexpr uint32_t kMaxUpdateRate = 1000;

/**
 * The self-contained Draft 2020-12 JSON Schema of the configuration, the "config" of the options
 * document. It mirrors ParseStatic(): a configuration that validates against it is one the node
 * accepts, but for the checks that need the driver (the names of its outputs, the types of their
 * buffers), which Initialize() makes. The node has no dynamic parameter, so no dynamic object.
 */
const char *const kConfigSchema = R"json({
    "$schema": "https://json-schema.org/draft/2020-12/schema",
    "title": "QCNode RobotBase configuration",
    "type": "object",
    "required": [ "static" ],
    "properties": {
        "static": {
            "type": "object",
            "required": [ "name", "id" ],
            "properties": {
                "name": { "type": "string", "minLength": 1, "description": "Node unique name" },
                "id": { "type": "integer", "minimum": 0, "maximum": 255 },
                "logLevel": { "enum": [ "VERBOSE", "DEBUG", "INFO", "WARN", "ERROR" ],
                              "default": "ERROR" },
                "odom_frame": { "type": "string", "minLength": 1, "maxLength": 63,
                                "default": "odom" },
                "base_frame": { "type": "string", "minLength": 1, "maxLength": 63,
                                "default": "base_link" },
                "update_rate": { "type": "integer", "minimum": 1, "maximum": 1000, "default": 50,
                                 "description": "State update rate in Hz" },
                "publish_odom_tf": { "type": "boolean", "default": false,
                                     "description": "Report the odom to base transform on tf" },
                "stamp_clock": { "enum": [ "realtime", "monotonic" ], "default": "realtime" },
                "cmd_vel_timeout_ms": { "type": "integer", "minimum": 0, "default": 0,
                                        "description": "Send one zero command when no command came for this long, 0 to disable" },
                "driver": {
                    "type": "object",
                    "properties": { "type": { "type": "string",
                                              "description": "A registered driver type" } },
                    "description": "The driver type and the parameters of that driver"
                },
                "outputBuffers": {
                    "type": "array",
                    "description": "For each output, the indices of its buffers in QCNodeInit_t::buffers, the same count for all; buffer k of every output make up frame buffer k",
                    "items": {
                        "type": "object",
                        "required": [ "name", "bufferIds" ],
                        "properties": {
                            "name": { "type": "string", "minLength": 1 },
                            "bufferIds": { "type": "array", "minItems": 1, "maxItems": 32,
                                           "uniqueItems": true,
                                           "items": { "type": "integer", "minimum": 0 } }
                        }
                    }
                },
                "globalBufferIdMap": {
                    "type": "array",
                    "description": "The frame descriptor slot of a buffer; defaults cmd_vel 0, odom 1, tf 2, battery_state 3, then the driver outputs in order",
                    "items": {
                        "type": "object",
                        "required": [ "name", "id" ],
                        "properties": {
                            "name": { "type": "string", "minLength": 1 },
                            "id": { "type": "integer", "minimum": 0, "maximum": 255 }
                        }
                    }
                }
            }
        }
    },
    "examples": [ { "static": {
        "name": "base0", "id": 0, "update_rate": 50,
        "driver": { "type": "agilex_ranger", "robot_model": "ranger_mini_v2" },
        "outputBuffers": [
            { "name": "odom", "bufferIds": [ 0, 1 ] },
            { "name": "battery_state", "bufferIds": [ 2, 3 ] },
            { "name": "system_state", "bufferIds": [ 4, 5 ] },
            { "name": "motion_state", "bufferIds": [ 6, 7 ] },
            { "name": "actuator_state", "bufferIds": [ 8, 9 ] } ] } } ]
})json";

Logger_Level_e ParseLogLevel( const std::string &level, bool &bValid )
{
    bValid = true;
    Logger_Level_e result = LOGGER_LEVEL_ERROR;
    if ( "VERBOSE" == level )
    {
        result = LOGGER_LEVEL_VERBOSE;
    }
    else if ( "DEBUG" == level )
    {
        result = LOGGER_LEVEL_DEBUG;
    }
    else if ( "INFO" == level )
    {
        result = LOGGER_LEVEL_INFO;
    }
    else if ( "WARN" == level )
    {
        result = LOGGER_LEVEL_WARN;
    }
    else if ( "ERROR" != level )
    {
        bValid = false;
    }
    return result;
}

}   // namespace

RobotBaseConfig::RobotBaseConfig( Logger &logger ) : NodeConfigBase( logger ) {}

QCStatus_e RobotBaseConfig::VerifyAndSet( const std::string config, std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;
    DataTree dt;
    RobotBaseConfig_t cfg;

    if ( m_bInUse )
    {
        // The configuration is in use by the impl, the driver and the frame buffers.
        errors = "the node is initialized, its configuration cannot change, ";
        status = QC_STATUS_BAD_STATE;
    }
    else
    {
        status = NodeConfigBase::VerifyAndSet( config, errors );
    }

    if ( QC_STATUS_OK == status )
    {
        if ( QC_STATUS_OK == m_dataTree.Get( "static", dt ) )
        {
            status = ParseStatic( dt, cfg, errors );
        }
        else if ( m_dataTree.Exists( "dynamic" ) )
        {
            errors += "the RobotBase node has no dynamic parameter, ";
            status = QC_STATUS_UNSUPPORTED;
        }
        else
        {
            errors += "no static section, ";
            status = QC_STATUS_BAD_ARGUMENTS;
        }
    }

    if ( QC_STATUS_OK == status )
    {
        m_config = cfg;
    }

    return status;
}

QCStatus_e RobotBaseConfig::ParseStatic( DataTree &dt, RobotBaseConfig_t &cfg, std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;

    uint32_t id = dt.Get<uint32_t>( "id", UINT32_MAX );
    if ( id > UINT8_MAX )
    {
        errors += "the id is empty or larger than 255, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }
    cfg.nodeId.name = dt.Get<std::string>( "name", "" );
    cfg.nodeId.id = static_cast<uint8_t>( id );
    cfg.nodeId.type = QC_NODE_TYPE_ROBOT_BASE;

    // Read here as well as by NodeConfigBase, which takes it on the first configuration only:
    // the node passes it to NodeBase::Init() on every Initialize().
    bool bValid = true;
    cfg.logLevel = ParseLogLevel( dt.Get<std::string>( "logLevel", "ERROR" ), bValid );
    if ( !bValid )
    {
        errors += "invalid logLevel, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    // The node runs its own state thread and reports through the callback, on the CPU.
    cfg.executeMode = QC_EXECUTE_MODE_ASYNC;
    cfg.processor = QC_PROCESSOR_CPU;

    cfg.odomFrame = dt.Get<std::string>( "odom_frame", "odom" );
    cfg.baseFrame = dt.Get<std::string>( "base_frame", "base_link" );
    cfg.updateRate = dt.Get<uint32_t>( "update_rate", 50 );
    cfg.publishOdomTf = dt.Get<bool>( "publish_odom_tf", false );
    cfg.cmdVelTimeoutMs = dt.Get<uint32_t>( "cmd_vel_timeout_ms", 0 );

    std::string stampClock = dt.Get<std::string>( "stamp_clock", "realtime" );
    if ( "realtime" == stampClock )
    {
        cfg.realtimeStamp = true;
    }
    else if ( "monotonic" == stampClock )
    {
        cfg.realtimeStamp = false;
    }
    else
    {
        errors += "invalid stamp_clock " + stampClock + ", expected realtime or monotonic, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    if ( ( 0 == cfg.updateRate ) || ( cfg.updateRate > kMaxUpdateRate ) )
    {
        errors += "update_rate must be in [1, " + std::to_string( kMaxUpdateRate ) + "], ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    if ( cfg.odomFrame.empty() || ( cfg.odomFrame.size() > QRB::Memory::QRB_FRAME_ID_MAX_LEN ) ||
         cfg.baseFrame.empty() || ( cfg.baseFrame.size() > QRB::Memory::QRB_FRAME_ID_MAX_LEN ) )
    {
        errors += "odom_frame and base_frame must have 1 to " +
                  std::to_string( QRB::Memory::QRB_FRAME_ID_MAX_LEN ) + " characters, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    // The driver object is passed to the driver as is. driver.type may be missing when the
    // application gives the driver itself, see RobotBase::Initialize().
    DataTree driver;
    if ( QC_STATUS_OK == dt.Get( "driver", driver ) )
    {
        cfg.driverType = driver.Get<std::string>( "type", "" );
        cfg.driverConfig = driver.Dump();
    }
    else
    {
        cfg.driverConfig = "{}";
    }

    // outputBuffers: the buffers of each output, by index in QCNodeInit_t::buffers. The names and
    // the buffer types are checked at Initialize(), against the outputs of the driver.
    std::vector<DataTree> outputBuffers;
    QCStatus_e status2 = dt.Get( "outputBuffers", outputBuffers );
    if ( QC_STATUS_OK != status2 )
    {
        errors += "no outputBuffers, or it is not an array, ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }
    else
    {
        std::set<std::string> names;
        std::set<uint32_t> used;
        for ( DataTree &entry : outputBuffers )
        {
            RobotBaseOutputBuffers_t output;
            output.name = entry.Get<std::string>( "name", "" );
            output.bufferIds = entry.Get<uint32_t>( "bufferIds", std::vector<uint32_t>{} );
            if ( output.name.empty() || output.bufferIds.empty() )
            {
                errors += "an outputBuffers entry needs a name and bufferIds, ";
                status = QC_STATUS_BAD_ARGUMENTS;
                continue;
            }
            if ( kRobotBaseCmdVelName == output.name )
            {
                errors += "cmd_vel is an input and takes no outputBuffers, ";
                status = QC_STATUS_BAD_ARGUMENTS;
            }
            if ( !names.insert( output.name ).second )
            {
                errors += "outputBuffers lists " + output.name + " twice, ";
                status = QC_STATUS_BAD_ARGUMENTS;
            }
            if ( output.bufferIds.size() > QCNODE_ROBOT_BASE_MAX_FRAME_BUFFERS )
            {
                errors += "outputBuffers " + output.name + " has more than " +
                          std::to_string( QCNODE_ROBOT_BASE_MAX_FRAME_BUFFERS ) + " buffers, ";
                status = QC_STATUS_BAD_ARGUMENTS;
            }
            for ( uint32_t bufferId : output.bufferIds )
            {
                if ( !used.insert( bufferId ).second )
                {
                    errors += "the buffer " + std::to_string( bufferId ) +
                              " of QCNodeInit_t::buffers is given twice, ";
                    status = QC_STATUS_BAD_ARGUMENTS;
                }
            }
            if ( ( !cfg.outputBuffers.empty() ) &&
                 ( cfg.outputBuffers[0].bufferIds.size() != output.bufferIds.size() ) )
            {
                errors += "every output needs the same number of buffers, ";
                status = QC_STATUS_BAD_ARGUMENTS;
            }
            cfg.outputBuffers.push_back( output );
        }
    }

    // globalBufferIdMap: the frame descriptor slot of each buffer.
    for ( uint32_t i = 0; i < ROBOT_BASE_BUFFER_COMMON_MAX; i++ )
    {
        cfg.globalBufferIds[i] = i;
    }
    std::vector<DataTree> globalBufferIdMap;
    status2 = dt.Get( "globalBufferIdMap", globalBufferIdMap );
    if ( QC_STATUS_OUT_OF_BOUND == status2 )
    {
        /* OK if not configured, the defaults apply */
    }
    else if ( QC_STATUS_OK != status2 )
    {
        errors += "the globalBufferIdMap is invalid, ";
        status = status2;
    }
    else
    {
        std::set<std::string> names;
        for ( DataTree &entry : globalBufferIdMap )
        {
            std::string name = entry.Get<std::string>( "name", "" );
            uint32_t slot = entry.Get<uint32_t>( "id", UINT32_MAX );
            if ( name.empty() || ( UINT32_MAX == slot ) )
            {
                errors += "a globalBufferIdMap entry needs a name and an id, ";
                status = QC_STATUS_BAD_ARGUMENTS;
                continue;
            }
            if ( !names.insert( name ).second )
            {
                errors += "globalBufferIdMap lists " + name + " twice, ";
                status = QC_STATUS_BAD_ARGUMENTS;
            }
            if ( slot > kRobotBaseMaxSlot )
            {
                errors += "the globalBufferIdMap id of " + name + " is larger than " +
                          std::to_string( kRobotBaseMaxSlot ) + ", ";
                status = QC_STATUS_BAD_ARGUMENTS;
            }
            int common = RobotBaseCommonIndex( name );
            if ( common >= 0 )
            {
                cfg.globalBufferIds[common] = slot;
            }
            else
            {
                // A driver output: checked against the driver once it is created.
                cfg.extraGlobalBufferIds.push_back( { name, slot } );
            }
        }
    }

    return status;
}

QCStatus_e RobotBaseConfig::GetOptions( std::string &options )
{
    QCStatus_e status = QC_STATUS_OK;
    DataTree dt;
    DataTree schema;
    std::string errors;

    status = schema.Load( kConfigSchema, errors );
    if ( QC_STATUS_OK == status )
    {
        // The registered drivers, known at run time only.
        std::vector<std::string> types = GetRobotBaseDriverTypes();
        if ( !types.empty() )
        {
            schema.Set( "properties.static.properties.driver.properties.type.enum", types );
        }

        dt.Set<uint32_t>( "version", QCNODE_ROBOT_BASE_VERSION );
        dt.Set( "config", schema );

        std::vector<DataTree> inputs;
        std::vector<DataTree> outputs;
        std::vector<DataTree> idMap;
        {
            std::lock_guard<std::mutex> lock( m_optionsMutex );
            for ( const BufferInfo_t &buffer : m_buffers )
            {
                DataTree entry;
                entry.Set<std::string>( "name", buffer.name );
                if ( 0 != buffer.payloadSize )
                {
                    // A tf buffer: its transforms in pBuf, a DMA buffer of this size from
                    // offset.
                    entry.Set<std::string>( "bufferType", "raw" );
                    entry.Set<uint32_t>( "bufferProps.size",
                                         static_cast<uint32_t>( buffer.payloadSize ) );
                    entry.Set<std::string>( "bufferProps.allocatorType", "dma" );
                }
                else
                {
                    // A descriptor that holds its data itself, no pBuf: see CreateBuffers of the
                    // driver for the extra outputs, the QRB descriptor type for the common ones.
                    entry.Set<std::string>( "bufferType", "custom" );
                }
                ( buffer.bInput ? inputs : outputs ).push_back( entry );

                DataTree slot;
                slot.Set<std::string>( "name", buffer.name );
                slot.Set<uint32_t>( "id", buffer.globalBufferId );
                idMap.push_back( slot );
            }
        }
        dt.Set( "buffers.inputs", inputs );
        dt.Set( "buffers.outputs", outputs );
        dt.Set( "bufferIdMap", idMap );
        options = dt.Dump();
    }
    else
    {
        QC_ERROR( "the configuration schema does not load: %s", errors.c_str() );
        options = "{}";
    }

    return status;
}

const QCNodeConfigBase_t &RobotBaseConfig::Get()
{
    return m_config;
}

void RobotBaseConfig::SetBuffers( const std::vector<BufferInfo_t> &buffers )
{
    std::lock_guard<std::mutex> lock( m_optionsMutex );
    m_buffers = buffers;
    m_config.inputs.clear();
    m_config.outputs.clear();
    for ( const BufferInfo_t &buffer : buffers )
    {
        // QCBufferDescriptorInfo_t has no props for a descriptor that holds its data itself;
        // BufferProps_t of the payload size, 0 and no allocator for those. A payload, data in
        // pBuf, is a DMA buffer.
        const bool bPayload = ( 0 != buffer.payloadSize );
        QCBufferDescriptorInfo_t info(
                buffer.name, bPayload ? QC_BUFFER_TYPE_RAW : QC_BUFFER_TYPE_CUSTOM_4,
                Memory::BufferProps_t( buffer.payloadSize,
                                       bPayload ? Memory::QC_MEMORY_ALLOCATOR_DMA
                                                : Memory::QC_MEMORY_ALLOCATOR_HEAP ) );
        ( buffer.bInput ? m_config.inputs : m_config.outputs ).push_back( info );
    }
    m_config.numOfEntries = static_cast<uint32_t>( buffers.size() );
    m_bInUse = true;
}

void RobotBaseConfig::Reset()
{
    std::lock_guard<std::mutex> lock( m_optionsMutex );
    m_buffers.clear();
    m_config.inputs.clear();
    m_config.outputs.clear();
    m_config.numOfEntries = 0;
    m_bInUse = false;
}

}   // namespace Node
}   // namespace QC
