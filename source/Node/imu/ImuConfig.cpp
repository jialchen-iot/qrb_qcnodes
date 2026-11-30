// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "QC/Node/Imu.hpp"

#include <cmath>
#include <cstdint>
#include <exception>
#include <vector>

namespace QC
{
namespace Node
{

namespace
{

/** @brief A default of a type that is not the one @p value has, for GetTyped(). */
std::string OtherDefault( const std::string &value )
{
    return value + "?";
}

bool OtherDefault( bool value )
{
    return false == value;
}

uint32_t OtherDefault( uint32_t value )
{
    return value + 1u;
}

/**
 * @brief Reads a key of the type T, and reports a value of another type.
 *
 * DataTree::Get() gives the default for a value it cannot convert to T, which nothing tells from
 * the value being the default, so the misspelled "configureDevice": "true" would be taken for
 * false. Asked twice with two defaults, a value that converts gives the same both times, one that
 * does not gives the two defaults.
 *
 * @return The value, or @p defaultValue if the key is absent or of another type.
 */
template<typename T>
T GetTyped( DataTree &dt, const std::string &key, const T &defaultValue, std::string &errors,
            bool &bOk )
{
    T value = defaultValue;

    if ( dt.Exists( key ) )
    {
        const T first = dt.Get<T>( key, defaultValue );
        const T second = dt.Get<T>( key, OtherDefault( defaultValue ) );

        if ( first == second )
        {
            value = first;
        }
        else
        {
            errors += key + " has the wrong type, ";
            bOk = false;
        }
    }

    return value;
}

/**
 * @brief Reads a standard deviation array: three finite numbers, not negative. A key that is
 * absent leaves @p out unchanged, a key that is not such an array is an error.
 */
bool GetStddev( DataTree &dt, const std::string &key, double ( &out )[3], std::string &errors )
{
    bool bOk = true;

    if ( dt.Exists( key ) )
    {
        // DataTree::Get() gives the default, here empty, for a value that is not an array of
        // numbers.
        const std::vector<double> values = dt.Get( key, std::vector<double>() );

        if ( 3u != values.size() )
        {
            errors += key + " must be an array of 3 numbers, ";
            bOk = false;
        }
        else
        {
            for ( size_t i = 0; i < 3u; i++ )
            {
                if ( ( false == std::isfinite( values[i] ) ) || ( values[i] < 0.0 ) )
                {
                    errors += key + " must be finite and not negative, ";
                    bOk = false;
                    break;
                }
                out[i] = values[i];
            }
        }
    }

    return bOk;
}

}   // namespace

ImuConfig::ImuConfig( Logger &logger ) : NodeConfigBase( logger ) {}

QCStatus_e ImuConfig::VerifyAndSet( const std::string config, std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;
    DataTree dt;

    try
    {
        status = NodeConfigBase::VerifyAndSet( config, errors );
    }
    catch ( const std::exception &e )
    {
        // DataTree::Load() lets some exceptions of the JSON parser through, e.g. for 1e999: a
        // configuration is not worth ending the process for.
        errors += std::string( "the configuration cannot be loaded: " ) + e.what() + ", ";
        status = QC_STATUS_BAD_ARGUMENTS;
    }

    if ( QC_STATUS_OK == status )
    {
        status = m_dataTree.Get( "static", dt );
        if ( QC_STATUS_OK != status )
        {
            errors += "no static section, ";
        }
    }

    if ( QC_STATUS_OK == status )
    {
        const ImuConfig_t defaults;
        ImuConfig_t cfg;
        bool bOk = true;
        uint32_t id = 0;

        cfg.port = GetTyped<std::string>( dt, "port", defaults.port, errors, bOk );
        cfg.baudrate = GetTyped<uint32_t>( dt, "baudrate", defaults.baudrate, errors, bOk );
        cfg.deviceId = GetTyped<std::string>( dt, "deviceId", defaults.deviceId, errors, bOk );
        cfg.frameId = GetTyped<std::string>( dt, "frameId", defaults.frameId, errors, bOk );
        cfg.configureDevice =
                GetTyped<bool>( dt, "configureDevice", defaults.configureDevice, errors, bOk );
        cfg.outputDataRate =
                GetTyped<uint32_t>( dt, "outputDataRate", defaults.outputDataRate, errors, bOk );
        cfg.queueSize = GetTyped<uint32_t>( dt, "queueSize", defaults.queueSize, errors, bOk );
        cfg.timeoutMs = GetTyped<uint32_t>( dt, "timeoutMs", defaults.timeoutMs, errors, bOk );
        const std::string timeSource =
                GetTyped<std::string>( dt, "timeSource", "mti_utc", errors, bOk );
        const std::string clock = GetTyped<std::string>( dt, "clock", "realtime", errors, bOk );

        if ( false == dt.Exists( "id" ) )
        {
            errors += "the id is empty, ";
            bOk = false;
        }
        else
        {
            id = GetTyped<uint32_t>( dt, "id", 0u, errors, bOk );
            if ( id > UINT8_MAX )
            {
                errors += "the id must be 0 to 255, ";
                bOk = false;
            }
        }

        if ( cfg.frameId.empty() )
        {
            errors += "the frameId is empty, ";
            bOk = false;
        }
        else if ( cfg.frameId.size() > QRB::Memory::QRB_FRAME_ID_MAX_LEN )
        {
            errors += "the frameId is longer than " +
                      std::to_string( QRB::Memory::QRB_FRAME_ID_MAX_LEN ) + " characters, ";
            bOk = false;
        }
        else
        {
            /* a valid frame id */
        }

        if ( ( 0 == cfg.outputDataRate ) || ( cfg.outputDataRate > UINT16_MAX ) )
        {
            errors += "outputDataRate must be 1 to 65535 Hz, ";
            bOk = false;
        }
        if ( ( 0 == cfg.queueSize ) || ( cfg.queueSize > QC_IMU_MAX_QUEUE_SIZE ) )
        {
            errors += "queueSize must be 1 to " + std::to_string( QC_IMU_MAX_QUEUE_SIZE ) + ", ";
            bOk = false;
        }
        if ( ( 0 == cfg.timeoutMs ) || ( cfg.timeoutMs > QC_IMU_MAX_TIMEOUT_MS ) )
        {
            errors += "timeoutMs must be 1 to " + std::to_string( QC_IMU_MAX_TIMEOUT_MS ) + ", ";
            bOk = false;
        }

        if ( "mti_utc" == timeSource )
        {
            cfg.timeSource = QC_IMU_TIME_SOURCE_MTI_UTC;
        }
        else if ( "mti_sample_time" == timeSource )
        {
            cfg.timeSource = QC_IMU_TIME_SOURCE_MTI_SAMPLE_TIME;
        }
        else if ( "host" == timeSource )
        {
            cfg.timeSource = QC_IMU_TIME_SOURCE_HOST;
        }
        else
        {
            errors += "timeSource must be mti_utc, mti_sample_time or host, ";
            bOk = false;
        }

        if ( "realtime" == clock )
        {
            cfg.clock = QC_IMU_CLOCK_REALTIME;
        }
        else if ( "monotonic" == clock )
        {
            cfg.clock = QC_IMU_CLOCK_MONOTONIC;
        }
        else
        {
            errors += "clock must be realtime or monotonic, ";
            bOk = false;
        }

        // Each of them reports its own error: do not stop at the first.
        const bool bOrientation =
                GetStddev( dt, "orientationStddev", cfg.orientationStddev, errors );
        const bool bAngular =
                GetStddev( dt, "angularVelocityStddev", cfg.angularVelocityStddev, errors );
        const bool bLinear =
                GetStddev( dt, "linearAccelerationStddev", cfg.linearAccelerationStddev, errors );
        bOk = bOk && bOrientation && bAngular && bLinear;

        if ( bOk )
        {
            cfg.nodeId.name = dt.Get<std::string>( "name", "" );
            cfg.nodeId.id = static_cast<uint8_t>( id );
            cfg.nodeId.type = QC_NODE_TYPE_IMU;
            m_config = cfg;
        }
        else
        {
            status = QC_STATUS_BAD_ARGUMENTS;
        }
    }

    return status;
}

QCStatus_e ImuConfig::GetOptions( std::string &options )
{
    if ( m_options.empty() )
    {
        DataTree dt;
        dt.Set<std::string>( "description", "IMU node configuration options" );
        dt.Set<std::string>( "static.name", "Node name" );
        dt.Set<std::string>( "static.id", "Node id, 0 to 255" );
        dt.Set<std::string>( "static.port", "Serial port of the sensor, e.g. /dev/ttyUSB0. Empty "
                                            "scans for the USB serial ports of Xsens and FTDI "
                                            "adapters, never the on-board UARTs" );
        dt.Set<std::string>( "static.baudrate", "Baudrate of the sensor, default 0 (detect)" );
        dt.Set<std::string>( "static.deviceId",
                             "Hexadecimal device id, empty takes the first MTi found" );
        dt.Set<std::string>( "static.frameId", "Frame id of the samples, default imu_link" );
        dt.Set<std::string>( "static.configureDevice",
                             "Write the output configuration to the sensor, which keeps it, "
                             "default false" );
        dt.Set<std::string>( "static.outputDataRate",
                             "Output rate in Hz with configureDevice, default 100" );
        dt.Set<std::string>( "static.timeSource", "mti_utc (default), mti_sample_time or host" );
        dt.Set<std::string>( "static.clock", "Timestamp clock, realtime (default) or monotonic" );
        dt.Set<std::string>( "static.orientationStddev",
                             "Orientation standard deviation x, y, z in rad, default 0, 0, 0" );
        dt.Set<std::string>( "static.angularVelocityStddev",
                             "Angular velocity standard deviation in rad/s, default 0, 0, 0" );
        dt.Set<std::string>( "static.linearAccelerationStddev",
                             "Linear acceleration standard deviation in m/s^2, default 0, 0, 0" );
        dt.Set<std::string>( "static.queueSize",
                             "Samples queued between the sensor and the callback, default 32" );
        dt.Set<std::string>( "static.timeoutMs", "Time without any sample, default 1000" );
        m_options = dt.Dump();
    }
    options = m_options;
    return QC_STATUS_OK;
}

const QCNodeConfigBase_t &ImuConfig::Get()
{
    return m_config;
}

}   // namespace Node
}   // namespace QC
