// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * The XsensDevice on top of the Xsens Device API (XDA), the xspublic library of the Xsens MTi ROS 2
 * driver. The sensor is found, opened, configured and read as xdainterface.cpp of that driver does.
 *
 * XDA reports failures as return values, but it is a large library on threads of its own, so the
 * calls into it are fenced: an exception becomes an error of the call instead of ending the
 * process.
 */

#include "XsensIface.hpp"
#include "XsensTime.hpp"

#include <xscommon/journaller.h>
#include <xscontroller/xscallback.h>
#include <xscontroller/xsconnectivitystate.h>
#include <xscontroller/xscontrol_def.h>
#include <xscontroller/xsdevice_def.h>
#include <xscontroller/xsscanner.h>
#include <xstypes/xsdatapacket.h>
#include <xstypes/xsoutputconfigurationarray.h>
#include <xstypes/xsportinfo.h>
#include <xstypes/xsresultvalue.h>

#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstring>
#include <exception>
#include <utility>

/* The global journaller XDA writes its debug messages to. The application owns it, and has none:
 * XDA then does not journal. */
Journaller *gJournal = nullptr;

namespace QC
{
namespace libs
{
namespace XsensIface
{

namespace
{

std::string ToUpper( std::string text )
{
    std::transform( text.begin(), text.end(), text.begin(),
                    []( unsigned char c ) { return static_cast<char>( std::toupper( c ) ); } );
    return text;
}

/** @brief The XDA callback: converts the packets and the events, and passes them on. */
class XdaCallback final : public XsCallback
{
public:
    /** @brief Sets what the callback passes on. Called while XDA does not call the callback. */
    void Set( PacketCallback_t onPacket, ErrorCallback_t onError )
    {
        m_unwrapper.Reset();
        m_onPacket = std::move( onPacket );
        m_onError = std::move( onError );
    }

    /** @brief Called after XDA was told to forget the callback. */
    void Clear()
    {
        m_onPacket = nullptr;
        m_onError = nullptr;
    }

protected:
    void onLiveDataAvailable( XsDevice * /*device*/, const XsDataPacket *pPacket ) override
    {
        if ( ( nullptr != pPacket ) && ( nullptr != m_onPacket ) )
        {
            XsensPacket_t packet;
            Convert( *pPacket, packet );
            m_onPacket( packet );
        }
    }

    void onError( XsDevice * /*device*/, XsResultValue error ) override
    {
        if ( nullptr != m_onError )
        {
            std::string text = XsResultValue_toString( error );
            if ( XRV_DATAOVERFLOW == error )
            {
                text += ": the baudrate is too low for the output rate, raise the baudrate of "
                        "the sensor or lower its output rate";
            }
            m_onError( text );
        }
    }

    void onConnectivityChanged( XsDevice * /*device*/, XsConnectivityState newState ) override
    {
        // The sensor stops sending when it is unplugged: say why, instead of leaving the user with
        // the timeouts only.
        if ( ( nullptr != m_onError ) &&
             ( ( XCS_Disconnected == newState ) || ( XCS_Rejected == newState ) ) )
        {
            m_onError( "the sensor was disconnected" );
        }
    }

    void onWakeupReceived( XsDevice * /*device*/ ) override
    {
        // A sensor that was powered or reset says so, and is back in its configuration mode.
        if ( nullptr != m_onError )
        {
            m_onError( "the sensor was reset (wakeup received), it no longer measures" );
        }
    }

private:
    void Convert( const XsDataPacket &in, XsensPacket_t &out );

    PacketCallback_t m_onPacket;
    ErrorCallback_t m_onError;
    SampleTimeUnwrapper m_unwrapper;
};

void XdaCallback::Convert( const XsDataPacket &in, XsensPacket_t &out )
{
    if ( in.containsOrientation() )
    {
        const XsQuaternion q = in.orientationQuaternion();
        out.hasOrientation = true;
        out.orientation[0] = q.x();
        out.orientation[1] = q.y();
        out.orientation[2] = q.z();
        out.orientation[3] = q.w();
    }

    if ( in.containsCalibratedGyroscopeData() )
    {
        const XsVector g = in.calibratedGyroscopeData();
        out.hasAngularVelocity = true;
        out.angularVelocity[0] = g[0];
        out.angularVelocity[1] = g[1];
        out.angularVelocity[2] = g[2];
    }

    if ( in.containsCalibratedAcceleration() )
    {
        const XsVector a = in.calibratedAcceleration();
        out.hasLinearAcceleration = true;
        out.linearAcceleration[0] = a[0];
        out.linearAcceleration[1] = a[1];
        out.linearAcceleration[2] = a[2];
    }

    if ( in.containsUtcTime() )
    {
        const XsTimeInfo utc = in.utcTime();
        out.hasUtcTime = UtcToNs( utc.m_year, utc.m_month, utc.m_day, utc.m_hour, utc.m_minute,
                                  utc.m_second, utc.m_nano, utc.m_valid, out.utcTimeNs );
    }

    if ( in.containsSampleTime64() )
    {
        // Coarse and fine sample time together, or the 64-bit sample time of the sensor: XDA
        // gives one count of ticks of 100 us, which does not wrap.
        out.hasSampleTime = true;
        out.sampleTime = in.sampleTime64();
    }
    else if ( in.containsSampleTimeFine() )
    {
        // The fine sample time alone wraps after a day.
        out.hasSampleTime = true;
        out.sampleTime = m_unwrapper.Unwrap( in.sampleTimeFine() );
    }
    else
    {
        /* no sample time */
    }

    if ( in.containsPacketCounter() )
    {
        out.hasPacketCounter = true;
        out.packetCounter = in.packetCounter();
    }
}

class XsensDeviceXda final : public XsensDevice
{
public:
    XsensDeviceXda() = default;
    ~XsensDeviceXda() override { Close(); }

    QCStatus_e Open( const XsensOpenParams_t &params, XsensDeviceInfo_t &info,
                     std::string &errors ) override;
    QCStatus_e Start( PacketCallback_t onPacket, ErrorCallback_t onError,
                      std::string &errors ) override;
    QCStatus_e Stop() override;
    void Close() override;

private:
    QCStatus_e OpenSensor( const XsensOpenParams_t &params, XsensDeviceInfo_t &info,
                           std::string &errors );
    bool FindPort( const XsensOpenParams_t &params, XsBaudRate baudrate, XsPortInfo &port,
                   std::string &errors ) const;
    bool ConfigureOutput( uint32_t outputDataRate, std::string &errors );
    void Detach();

    XsControl *m_pControl = nullptr;
    XsDevice *m_pDevice = nullptr;
    XsPortInfo m_port;
    XdaCallback m_callback;
    bool m_bMeasuring = false;
};

bool XsensDeviceXda::FindPort( const XsensOpenParams_t &params, XsBaudRate baudrate,
                               XsPortInfo &port, std::string &errors ) const
{
    const std::string wantedId = ToUpper( params.deviceId );

    if ( params.port.empty() )
    {
        // Scan for the sensor, and take the first MTi, or the one with the wanted device id.
        const XsPortInfoArray ports = XsScanner::scanPorts( baudrate );
        for ( const XsPortInfo &candidate : ports )
        {
            const bool bMti = candidate.deviceId().isMti() || candidate.deviceId().isMtig();
            if ( bMti && ( wantedId.empty() ||
                           ( wantedId == ToUpper( candidate.deviceId().toString().c_str() ) ) ) )
            {
                port = candidate;
                break;
            }
        }
        if ( port.empty() )
        {
            errors = wantedId.empty() ? "no MTi device found"
                                      : "no MTi device found with the device id " + wantedId;
            errors += ": the scan looks at the USB serial ports of Xsens and FTDI adapters only, "
                      "give the port of a sensor on any other UART";
        }
    }
    else if ( 0 != access( params.port.c_str(), R_OK | W_OK ) )
    {
        // The scan of a port that cannot be opened finds no device: say what is wrong with it.
        errors = "cannot use " + params.port + ": " + std::strerror( errno );
    }
    else
    {
        port = XsPortInfo( params.port, baudrate );
        if ( false == XsScanner::scanPort( port, baudrate ) )
        {
            errors = "no MTi device found on " + params.port + ", verify the baudrate";
            port = XsPortInfo();
        }
        else if ( ( false == wantedId.empty() ) &&
                  ( wantedId != ToUpper( port.deviceId().toString().c_str() ) ) )
        {
            errors = "the device on " + params.port + " is " +
                     std::string( port.deviceId().toString().c_str() ) + ", not " + wantedId;
            port = XsPortInfo();
        }
        else
        {
            /* the wanted sensor */
        }
    }

    return false == port.empty();
}

QCStatus_e XsensDeviceXda::Open( const XsensOpenParams_t &params, XsensDeviceInfo_t &info,
                                 std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;

    errors.clear();
    if ( nullptr != m_pControl )
    {
        // The sensor that is open is not ours to close here.
        errors = "a sensor is already open";
        status = QC_STATUS_BAD_STATE;
    }
    else
    {
        try
        {
            status = OpenSensor( params, info, errors );
        }
        catch ( const std::exception &e )
        {
            errors = std::string( "XDA failed: " ) + e.what();
            status = QC_STATUS_FAIL;
        }

        if ( QC_STATUS_OK != status )
        {
            Close();
        }
    }

    return status;
}

QCStatus_e XsensDeviceXda::OpenSensor( const XsensOpenParams_t &params, XsensDeviceInfo_t &info,
                                       std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;
    XsBaudRate baudrate = XBR_Invalid;

    if ( 0 != params.baudrate )
    {
        baudrate = XsBaud::numericToRate( static_cast<int>( params.baudrate ) );
        if ( XBR_Invalid == baudrate )
        {
            errors = "unsupported baudrate " + std::to_string( params.baudrate );
            status = QC_STATUS_BAD_ARGUMENTS;
        }
    }

    if ( QC_STATUS_OK == status )
    {
        m_pControl = XsControl::construct();
        if ( nullptr == m_pControl )
        {
            errors = "failed to create the XDA control object";
            status = QC_STATUS_FAIL;
        }
    }

    if ( ( QC_STATUS_OK == status ) && ( false == FindPort( params, baudrate, m_port, errors ) ) )
    {
        status = QC_STATUS_FAIL;
    }

    if ( QC_STATUS_OK == status )
    {
        if ( false == m_pControl->openPort( m_port ) )
        {
            errors = "could not open " + std::string( m_port.portName().c_str() );
            status = QC_STATUS_FAIL;
        }
        else
        {
            m_pDevice = m_pControl->device( m_port.deviceId() );
            if ( nullptr == m_pDevice )
            {
                errors = "the opened port has no device";
                status = QC_STATUS_FAIL;
            }
        }
    }

    if ( QC_STATUS_OK == status )
    {
        info.port = m_port.portName().c_str();
        info.baudrate = static_cast<uint32_t>( XsBaud::rateToNumeric( m_port.baudrate() ) );
        info.deviceId = m_pDevice->deviceId().toString().c_str();
        info.productCode = m_pDevice->productCode().c_str();
        info.firmware = m_pDevice->firmwareVersion().toString().c_str();

        // As the driver does before it configures or starts the sensor, whatever mode it opened in.
        if ( false == m_pDevice->gotoConfig() )
        {
            errors = "could not put the sensor in configuration mode";
            status = QC_STATUS_FAIL;
        }
        else if ( params.configureOutput &&
                  ( false == ConfigureOutput( params.outputDataRate, errors ) ) )
        {
            status = QC_STATUS_FAIL;
        }
        else
        {
            /* the sensor is open, in configuration mode */
        }
    }

    return status;
}

bool XsensDeviceXda::ConfigureOutput( uint32_t outputDataRate, std::string &errors )
{
    bool bOk = true;

    if ( ( 0 == outputDataRate ) || ( outputDataRate > UINT16_MAX ) )
    {
        errors = "invalid output data rate " + std::to_string( outputDataRate );
        bOk = false;
    }
    else
    {
        // The sensor is in configuration mode, where its output can be configured.
        const uint16_t rate = static_cast<uint16_t>( outputDataRate );
        const XsDeviceId &id = m_pDevice->deviceId();
        XsOutputConfigurationArray config;

        // The packet counter and the times come with every packet, the data at the output rate.
        config.push_back( XsOutputConfiguration( XDI_PacketCounter, 0 ) );
        config.push_back( XsOutputConfiguration( XDI_SampleTimeFine, 0 ) );
        config.push_back( XsOutputConfiguration( XDI_UtcTime, 0 ) );
        config.push_back( XsOutputConfiguration( XDI_Acceleration, rate ) );
        config.push_back( XsOutputConfiguration( XDI_RateOfTurn, rate ) );
        if ( id.isAhrs() || id.isVru() || id.isGnss() )
        {
            // Only the sensors with a filter estimate the orientation.
            config.push_back( XsOutputConfiguration( XDI_Quaternion, rate ) );
        }

        if ( false == m_pDevice->setOutputConfiguration( config ) )
        {
            errors = "could not write the output configuration to the sensor";
            bOk = false;
        }
        else
        {
            // XDA does not fail for a rate the sensor cannot do: it corrects it, and tells the
            // configuration the sensor has now. Do not run at a rate other than the one asked for.
            for ( XsSize i = 0; bOk && ( i < config.size() ); i++ )
            {
                const XsOutputConfiguration &item = config[i];
                const XsDataIdentifier type =
                        static_cast<XsDataIdentifier>( item.m_dataIdentifier & XDI_FullTypeMask );
                const bool bData = ( XDI_Acceleration == type ) || ( XDI_RateOfTurn == type ) ||
                                   ( XDI_Quaternion == type );
                if ( bData && ( item.m_frequency != rate ) )
                {
                    errors = "the sensor cannot output the data at " + std::to_string( rate ) +
                             " Hz, it was set to " + std::to_string( item.m_frequency ) + " Hz";
                    bOk = false;
                }
            }
        }
    }

    return bOk;
}

QCStatus_e XsensDeviceXda::Start( PacketCallback_t onPacket, ErrorCallback_t onError,
                                  std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;
    bool bAttached = false;

    errors.clear();
    if ( ( nullptr == m_pDevice ) || m_bMeasuring )
    {
        errors = ( nullptr == m_pDevice ) ? "no sensor is open" : "the sensor measures already";
        status = QC_STATUS_BAD_STATE;
    }
    else
    {
        try
        {
            // Back to the configuration mode first, as the driver does: XDA sends nothing to put a
            // sensor in the measurement mode when it takes the sensor for measuring already, which
            // it does after a Stop() the sensor did not confirm. Then the sensor would stay silent.
            if ( false == m_pDevice->gotoConfig() )
            {
                errors = "could not put the sensor in configuration mode";
                status = QC_STATUS_FAIL;
            }
            else
            {
                m_callback.Set( std::move( onPacket ), std::move( onError ) );
                m_pDevice->addCallbackHandler( &m_callback );
                bAttached = true;
                if ( m_pDevice->gotoMeasurement() )
                {
                    m_bMeasuring = true;
                }
                else
                {
                    errors = "could not put the sensor in measurement mode";
                    status = QC_STATUS_FAIL;
                }
            }
        }
        catch ( const std::exception &e )
        {
            errors = std::string( "XDA failed: " ) + e.what();
            status = QC_STATUS_FAIL;
        }

        if ( ( QC_STATUS_OK != status ) && bAttached )
        {
            Detach();
        }
    }

    return status;
}

void XsensDeviceXda::Detach()
{
    try
    {
        // Waits for the callback in flight: none runs after this.
        m_pDevice->removeCallbackHandler( &m_callback );
    }
    catch ( const std::exception & )
    {
        /* nothing more can be done about it */
    }
    m_callback.Clear();
}

QCStatus_e XsensDeviceXda::Stop()
{
    QCStatus_e status = QC_STATUS_OK;

    if ( false == m_bMeasuring )
    {
        status = QC_STATUS_BAD_STATE;
    }
    else
    {
        try
        {
            if ( false == m_pDevice->gotoConfig() )
            {
                // The sensor did not confirm: it may still send, and XDA still takes it for
                // measuring. Start() goes through the configuration mode again.
                status = QC_STATUS_FAIL;
            }
        }
        catch ( const std::exception & )
        {
            status = QC_STATUS_FAIL;
        }

        // Whatever the sensor said, the callback goes: none is called after Stop() returns.
        Detach();
        m_bMeasuring = false;
    }

    return status;
}

void XsensDeviceXda::Close()
{
    try
    {
        if ( m_bMeasuring )
        {
            (void) Stop();
        }
        if ( nullptr != m_pControl )
        {
            if ( false == m_port.empty() )
            {
                m_pControl->closePort( m_port );
            }
            m_pControl->destruct();
        }
    }
    catch ( const std::exception & )
    {
        /* the sensor is let go of in any case */
    }

    m_pControl = nullptr;
    m_pDevice = nullptr;
    m_bMeasuring = false;
    m_port = XsPortInfo();
}

}   // namespace

std::unique_ptr<XsensDevice> CreateXdaDevice()
{
    return std::make_unique<XsensDeviceXda>();
}

}   // namespace XsensIface
}   // namespace libs
}   // namespace QC
