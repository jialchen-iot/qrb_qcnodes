// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

// ILidarDriver over Livox-SDK2 (MID-360, HAP, ...).
//
// driverConfig schema:
//   {
//     "sdkConfigPath":   "/etc/livox/MID360_config.json",  required
//     "hostIp":          "192.168.1.50",                     optional, passed to LivoxLidarSdkInit
//     "lidarIp":         "192.168.1.12",                     optional, only this device is used
//     "configureDevice": true                                optional, default true
//   }
//
// When configureDevice is true the driver configures every discovered device
// the same way livox_ros_driver2 does, from the "lidar_configs" array of the
// SDK configuration file:
//   "lidar_configs": [ { "ip": "192.168.1.12", "pcl_data_type": 1, "pattern_mode": 0,
//                        "extrinsic_parameter": { "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
//                                                 "x": 0, "y": 0, "z": 0 } } ]
// pcl_data_type / pattern_mode of -1 (or absent) leave the device setting
// untouched. The work mode is then switched to Normal, which starts streaming.

#include "ILidarDriver.hpp"

#include "QC/Common/DataTree.hpp"
#include "QC/Infras/Log/Logger.hpp"

#include "livox_lidar_api.h"
#include "livox_lidar_def.h"

#include <arpa/inet.h>

#include <array>
#include <atomic>
#include <cstring>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <vector>

namespace QC
{
namespace Library
{

namespace
{

// Livox-SDK2 timestamp types, see livox_ros_driver2 comm.h TimestampType.
constexpr uint8_t LIVOX_TIMESTAMP_NO_SYNC = 0;

// A Livox point cloud UDP packet carries at most a few hundred points (96 on
// MID-360); this bounds the per-packet conversion scratch buffer.
constexpr uint32_t LIVOX_MAX_POINTS_PER_PACKET = 1440;

// Device types and line counts, as livox_ros_driver2 GetLaserLineNumber().
constexpr uint8_t LIVOX_DEV_TYPE_MID360 = 9;
constexpr uint8_t LIVOX_DEV_TYPE_INDUSTRIAL_HAP = 10;
constexpr uint8_t LIVOX_DEV_TYPE_MID360S = 35;

// Each configuration command is retried this many times before the device is
// reported as CONFIG_FAILED. Retries are re-issued from the SDK callback
// thread without sleeping; the SDK command timeout already spaces them.
constexpr uint32_t LIVOX_CONFIG_MAX_RETRIES = 3;

uint16_t GetLineNumber( uint8_t devType )
{
    uint16_t lines = 1U;
    if ( ( LIVOX_DEV_TYPE_MID360 == devType ) || ( LIVOX_DEV_TYPE_MID360S == devType ) )
    {
        lines = 4U;
    }
    else if ( LIVOX_DEV_TYPE_INDUSTRIAL_HAP == devType )
    {
        lines = 6U;
    }
    return lines;
}

bool ParseIpv4( const std::string &ip, uint32_t &handle )
{
    // A Livox device handle is the lidar IPv4 address in network byte order.
    struct in_addr addr;
    bool bOk = ( 1 == inet_pton( AF_INET, ip.c_str(), &addr ) );
    if ( bOk )
    {
        handle = addr.s_addr;
    }
    return bOk;
}

/** @brief One "lidar_configs" entry of the SDK configuration file. */
typedef struct LivoxDeviceConfig
{
    int32_t pclDataType = -1;   /**< LivoxLidarPointDataType, -1 keeps the device setting */
    int32_t patternMode = -1;   /**< LivoxLidarScanPattern, -1 keeps the device setting */
    bool bHasExtrinsic = false;
    LivoxLidarInstallAttitude extrinsic;
} LivoxDeviceConfig_t;

typedef enum
{
    CONFIG_STEP_PCL_DATA_TYPE = 0,
    CONFIG_STEP_SCAN_PATTERN,
    CONFIG_STEP_INSTALL_ATTITUDE,
    CONFIG_STEP_WORK_MODE,
    CONFIG_STEP_DONE
} ConfigStep_e;

typedef struct DeviceState
{
    LivoxDeviceConfig_t config;
    ConfigStep_e step = CONFIG_STEP_PCL_DATA_TYPE;
    uint32_t retries = 0;
} DeviceState_t;

// Livox-SDK2 keeps one global context per process: one init, one set of
// callbacks. Only one LivoxDriver may own it at a time.
std::atomic<bool> g_bSdkOwned( false );

class LivoxDriver : public ILidarDriver
{
public:
    LivoxDriver() = default;
    ~LivoxDriver() override { Uninit(); }

    QCStatus_e Init( const std::string &driverConfigJson, std::string &errors ) override;
    void SetPacketCallback( PacketCallback_t callback ) override;
    void SetEventCallback( EventCallback_t callback ) override;
    bool HasFrameBoundary() const override { return false; }   // Livox has no scan boundary
    QCStatus_e Start() override;
    QCStatus_e Stop() override;
    void Uninit() override;

private:
    QCStatus_e ParseDriverConfig( const std::string &driverConfigJson, std::string &errors );
    QCStatus_e ParseLidarConfigs( std::string &errors );

    static void OnPointCloud( const uint32_t handle, const uint8_t devType,
                              LivoxLidarEthernetPacket *pData, void *pClientData );
    static void OnInfoChange( const uint32_t handle, const LivoxLidarInfo *pInfo,
                              void *pClientData );
    static void OnControlResponse( livox_status status, uint32_t handle,
                                   LivoxLidarAsyncControlResponse *pResponse, void *pClientData );

    void HandlePacket( uint32_t handle, uint8_t devType, const LivoxLidarEthernetPacket *pData );
    void HandleInfoChange( uint32_t handle, const LivoxLidarInfo *pInfo );
    void HandleControlResponse( livox_status status, uint32_t handle,
                                const LivoxLidarAsyncControlResponse *pResponse );
    void SendConfigStep( uint32_t handle );
    void Emit( LidarDriverEvent_e event, const std::string &detail );

    template<typename RawPoint>
    uint32_t Convert( const LivoxLidarEthernetPacket *pData, float scale, uint16_t lines );

private:
    // Settings, fixed after Init().
    std::string m_sdkConfigPath;
    std::string m_hostIp;
    bool m_bFilterHandle = false;
    uint32_t m_lidarHandle = 0U;
    bool m_bConfigureDevice = true;
    std::map<std::string, LivoxDeviceConfig_t> m_deviceConfigs;   // keyed by IPv4 string

    bool m_bInitialized = false;
    bool m_bStarted = false;

    // Guards the callbacks, so that SetXxxCallback( nullptr ) returns only
    // once no callback is running.
    std::mutex m_cbLock;
    PacketCallback_t m_packetCb;
    EventCallback_t m_eventCb;

    // Guards m_devices; never held while calling into the SDK or a callback.
    std::mutex m_devLock;
    std::map<uint32_t, DeviceState_t> m_devices;

    // Only touched from the single SDK point cloud thread.
    std::array<LidarPoint_t, LIVOX_MAX_POINTS_PER_PACKET> m_scratch;
};

QCStatus_e LivoxDriver::ParseDriverConfig( const std::string &driverConfigJson,
                                           std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;
    DataTree dt;

    status = dt.Load( driverConfigJson, errors );
    if ( QC_STATUS_OK == status )
    {
        m_sdkConfigPath = dt.Get<std::string>( "sdkConfigPath", "" );
        if ( m_sdkConfigPath.empty() )
        {
            errors += "driverConfig.sdkConfigPath is empty, ";
            status = QC_STATUS_BAD_ARGUMENTS;
        }

        uint32_t unused = 0U;
        m_hostIp = dt.Get<std::string>( "hostIp", "" );
        if ( !m_hostIp.empty() && !ParseIpv4( m_hostIp, unused ) )
        {
            errors += "driverConfig.hostIp is not an IPv4 address, ";
            status = QC_STATUS_BAD_ARGUMENTS;
        }

        std::string lidarIp = dt.Get<std::string>( "lidarIp", "" );
        m_bFilterHandle = !lidarIp.empty();
        if ( m_bFilterHandle && !ParseIpv4( lidarIp, m_lidarHandle ) )
        {
            errors += "driverConfig.lidarIp is not an IPv4 address, ";
            status = QC_STATUS_BAD_ARGUMENTS;
        }

        m_bConfigureDevice = dt.Get<bool>( "configureDevice", true );
    }

    return status;
}

QCStatus_e LivoxDriver::ParseLidarConfigs( std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;
    std::ifstream file( m_sdkConfigPath );
    std::stringstream content;
    DataTree dt;
    std::vector<DataTree> entries;

    m_deviceConfigs.clear();

    if ( !file.is_open() )
    {
        errors += "cannot open driverConfig.sdkConfigPath " + m_sdkConfigPath + ", ";
        return QC_STATUS_BAD_ARGUMENTS;
    }
    content << file.rdbuf();

    status = dt.Load( content.str(), errors );
    if ( ( QC_STATUS_OK != status ) || !dt.Exists( "lidar_configs" ) )
    {
        // No "lidar_configs": every device is only switched to Normal mode.
        return status;
    }

    status = dt.Get( "lidar_configs", entries );
    for ( size_t i = 0; ( QC_STATUS_OK == status ) && ( i < entries.size() ); i++ )
    {
        DataTree &entry = entries[i];
        LivoxDeviceConfig_t cfg;
        uint32_t unused = 0U;
        std::string ip = entry.Get<std::string>( "ip", "" );

        if ( !ParseIpv4( ip, unused ) )
        {
            errors += "lidar_configs[" + std::to_string( i ) + "].ip is not an IPv4 address, ";
            status = QC_STATUS_BAD_ARGUMENTS;
            break;
        }

        cfg.pclDataType = entry.Get<int32_t>( "pcl_data_type", -1 );
        if ( ( -1 != cfg.pclDataType ) &&
             ( kLivoxLidarCartesianCoordinateHighData != cfg.pclDataType ) &&
             ( kLivoxLidarCartesianCoordinateLowData != cfg.pclDataType ) )
        {
            // Spherical data is valid for the SDK but not converted by HandlePacket().
            errors += "lidar_configs[" + std::to_string( i ) +
                      "].pcl_data_type must be 1 (high) or 2 (low), ";
            status = QC_STATUS_BAD_ARGUMENTS;
            break;
        }

        cfg.patternMode = entry.Get<int32_t>( "pattern_mode", -1 );
        if ( ( cfg.patternMode < -1 ) || ( cfg.patternMode > 2 ) )
        {
            errors += "lidar_configs[" + std::to_string( i ) + "].pattern_mode must be -1..2, ";
            status = QC_STATUS_BAD_ARGUMENTS;
            break;
        }

        cfg.bHasExtrinsic = entry.Exists( "extrinsic_parameter" );
        std::memset( &cfg.extrinsic, 0, sizeof( cfg.extrinsic ) );
        if ( cfg.bHasExtrinsic )
        {
            cfg.extrinsic.roll_deg = entry.Get<float>( "extrinsic_parameter.roll", 0.0f );
            cfg.extrinsic.pitch_deg = entry.Get<float>( "extrinsic_parameter.pitch", 0.0f );
            cfg.extrinsic.yaw_deg = entry.Get<float>( "extrinsic_parameter.yaw", 0.0f );
            cfg.extrinsic.x = entry.Get<int32_t>( "extrinsic_parameter.x", 0 );   // mm
            cfg.extrinsic.y = entry.Get<int32_t>( "extrinsic_parameter.y", 0 );
            cfg.extrinsic.z = entry.Get<int32_t>( "extrinsic_parameter.z", 0 );
        }

        m_deviceConfigs[ip] = cfg;
    }

    return status;
}

QCStatus_e LivoxDriver::Init( const std::string &driverConfigJson, std::string &errors )
{
    QCStatus_e status = QC_STATUS_OK;

    if ( m_bInitialized )
    {
        errors += "the livox driver is already initialized, ";
        return QC_STATUS_BAD_STATE;
    }

    status = ParseDriverConfig( driverConfigJson, errors );
    if ( ( QC_STATUS_OK == status ) && m_bConfigureDevice )
    {
        status = ParseLidarConfigs( errors );
    }

    if ( QC_STATUS_OK == status )
    {
        bool bExpected = false;
        if ( !g_bSdkOwned.compare_exchange_strong( bExpected, true ) )
        {
            errors += "Livox-SDK2 is already used by another lidar node in this process, ";
            status = QC_STATUS_BAD_STATE;
        }
    }

    if ( QC_STATUS_OK == status )
    {
        {
            std::lock_guard<std::mutex> lock( m_devLock );
            m_devices.clear();
        }

        DisableLivoxSdkConsoleLogger();
        if ( LivoxLidarSdkInit( m_sdkConfigPath.c_str(), m_hostIp.c_str() ) )
        {
            SetLivoxLidarInfoChangeCallback( &LivoxDriver::OnInfoChange, this );
            SetLivoxLidarPointCloudCallBack( &LivoxDriver::OnPointCloud, this );
            m_bInitialized = true;
        }
        else
        {
            errors += "LivoxLidarSdkInit failed with " + m_sdkConfigPath + ", ";
            g_bSdkOwned = false;
            status = QC_STATUS_FAIL;
        }
    }

    return status;
}

void LivoxDriver::SetPacketCallback( PacketCallback_t callback )
{
    std::lock_guard<std::mutex> lock( m_cbLock );
    m_packetCb = std::move( callback );
}

void LivoxDriver::SetEventCallback( EventCallback_t callback )
{
    std::lock_guard<std::mutex> lock( m_cbLock );
    m_eventCb = std::move( callback );
}

QCStatus_e LivoxDriver::Start()
{
    QCStatus_e status = QC_STATUS_OK;

    if ( !m_bInitialized )
    {
        status = QC_STATUS_BAD_STATE;
    }
    else if ( !m_bStarted )
    {
        // LivoxLidarSdkStart() is a no-op in Livox-SDK2 1.2.x, the SDK already
        // runs from LivoxLidarSdkInit(). It is called once for forward
        // compatibility.
        m_bStarted = LivoxLidarSdkStart();
        status = m_bStarted ? QC_STATUS_OK : QC_STATUS_FAIL;
    }

    return status;
}

QCStatus_e LivoxDriver::Stop()
{
    // Livox-SDK2 cannot pause the stream without a device command that would
    // also stop the motor; the node discards packets while it is stopped.
    return m_bInitialized ? QC_STATUS_OK : QC_STATUS_BAD_STATE;
}

void LivoxDriver::Uninit()
{
    if ( m_bInitialized )
    {
        m_bInitialized = false;
        m_bStarted = false;
        // Joins the SDK threads, so no callback runs once this returns.
        SetLivoxLidarInfoChangeCallback( nullptr, nullptr );
        SetLivoxLidarPointCloudCallBack( nullptr, nullptr );
        LivoxLidarSdkUninit();
        {
            std::lock_guard<std::mutex> lock( m_devLock );
            m_devices.clear();
        }
        g_bSdkOwned = false;
    }
}

void LivoxDriver::Emit( LidarDriverEvent_e event, const std::string &detail )
{
    std::lock_guard<std::mutex> lock( m_cbLock );
    if ( m_eventCb )
    {
        m_eventCb( event, detail.c_str() );
    }
}

void LivoxDriver::OnInfoChange( const uint32_t handle, const LivoxLidarInfo *pInfo,
                                void *pClientData )
{
    LivoxDriver *self = static_cast<LivoxDriver *>( pClientData );
    if ( ( nullptr != self ) && ( nullptr != pInfo ) )
    {
        self->HandleInfoChange( handle, pInfo );
    }
}

void LivoxDriver::HandleInfoChange( uint32_t handle, const LivoxLidarInfo *pInfo )
{
    if ( m_bFilterHandle && ( handle != m_lidarHandle ) )
    {
        return;
    }

    char ip[sizeof( pInfo->lidar_ip ) + 1];
    char sn[sizeof( pInfo->sn ) + 1];
    std::memcpy( ip, pInfo->lidar_ip, sizeof( pInfo->lidar_ip ) );
    std::memcpy( sn, pInfo->sn, sizeof( pInfo->sn ) );
    ip[sizeof( pInfo->lidar_ip )] = '\0';
    sn[sizeof( pInfo->sn )] = '\0';

    Emit( LIDAR_DRIVER_EVENT_DEVICE_CONNECTED, std::string( ip ) + " sn " + sn );

    if ( !m_bConfigureDevice )
    {
        return;
    }

    {
        std::lock_guard<std::mutex> lock( m_devLock );
        DeviceState_t dev;
        auto it = m_deviceConfigs.find( ip );
        if ( m_deviceConfigs.end() != it )
        {
            dev.config = it->second;
        }
        else
        {
            std::memset( &dev.config.extrinsic, 0, sizeof( dev.config.extrinsic ) );
        }
        // A re-connect restarts the sequence from scratch.
        m_devices[handle] = dev;
    }

    SendConfigStep( handle );
}

void LivoxDriver::SendConfigStep( uint32_t handle )
{
    livox_status ret = kLivoxLidarStatusSuccess;
    ConfigStep_e step = CONFIG_STEP_DONE;
    LivoxDeviceConfig_t cfg;

    {
        std::lock_guard<std::mutex> lock( m_devLock );
        auto it = m_devices.find( handle );
        if ( m_devices.end() == it )
        {
            return;
        }
        DeviceState_t &dev = it->second;

        // Skip the steps this device has nothing configured for.
        if ( ( CONFIG_STEP_PCL_DATA_TYPE == dev.step ) && ( -1 == dev.config.pclDataType ) )
        {
            dev.step = CONFIG_STEP_SCAN_PATTERN;
        }
        if ( ( CONFIG_STEP_SCAN_PATTERN == dev.step ) && ( -1 == dev.config.patternMode ) )
        {
            dev.step = CONFIG_STEP_INSTALL_ATTITUDE;
        }
        if ( ( CONFIG_STEP_INSTALL_ATTITUDE == dev.step ) && !dev.config.bHasExtrinsic )
        {
            dev.step = CONFIG_STEP_WORK_MODE;
        }
        step = dev.step;
        cfg = dev.config;
    }

    // Issued without m_devLock held: the SDK may answer on another thread
    // before the call returns.
    switch ( step )
    {
        case CONFIG_STEP_PCL_DATA_TYPE:
            ret = SetLivoxLidarPclDataType( handle,
                                            static_cast<LivoxLidarPointDataType>( cfg.pclDataType ),
                                            &LivoxDriver::OnControlResponse, this );
            break;
        case CONFIG_STEP_SCAN_PATTERN:
            ret = SetLivoxLidarScanPattern( handle,
                                            static_cast<LivoxLidarScanPattern>( cfg.patternMode ),
                                            &LivoxDriver::OnControlResponse, this );
            break;
        case CONFIG_STEP_INSTALL_ATTITUDE:
            ret = SetLivoxLidarInstallAttitude( handle, &cfg.extrinsic,
                                                &LivoxDriver::OnControlResponse, this );
            break;
        case CONFIG_STEP_WORK_MODE:
            ret = SetLivoxLidarWorkMode( handle, kLivoxLidarNormal, &LivoxDriver::OnControlResponse,
                                         this );
            break;
        default:
            break;
    }

    if ( ( CONFIG_STEP_DONE != step ) && ( kLivoxLidarStatusSuccess != ret ) )
    {
        // The command was not even sent, treat it as a failed response.
        HandleControlResponse( ret, handle, nullptr );
    }
}

void LivoxDriver::OnControlResponse( livox_status status, uint32_t handle,
                                     LivoxLidarAsyncControlResponse *pResponse,
                                     void *pClientData )
{
    LivoxDriver *self = static_cast<LivoxDriver *>( pClientData );
    if ( nullptr != self )
    {
        self->HandleControlResponse( status, handle, pResponse );
    }
}

void LivoxDriver::HandleControlResponse( livox_status status, uint32_t handle,
                                         const LivoxLidarAsyncControlResponse *pResponse )
{
    static const char *const kStepNames[] = { "PclDataType", "ScanPattern", "InstallAttitude",
                                              "WorkMode" };
    bool bOk = ( kLivoxLidarStatusSuccess == status ) &&
               ( ( nullptr == pResponse ) || ( 0U == pResponse->ret_code ) );
    bool bResend = false;
    bool bFailed = false;
    bool bDone = false;
    ConfigStep_e step = CONFIG_STEP_DONE;

    {
        std::lock_guard<std::mutex> lock( m_devLock );
        auto it = m_devices.find( handle );
        if ( ( m_devices.end() == it ) || ( CONFIG_STEP_DONE == it->second.step ) )
        {
            return;
        }
        DeviceState_t &dev = it->second;
        step = dev.step;

        if ( bOk )
        {
            dev.step = static_cast<ConfigStep_e>( dev.step + 1 );
            dev.retries = 0U;
            bDone = ( CONFIG_STEP_DONE == dev.step );
            bResend = !bDone;
        }
        else if ( dev.retries < LIVOX_CONFIG_MAX_RETRIES )
        {
            dev.retries++;
            bResend = true;
        }
        else
        {
            // Give up on this device; it keeps whatever state it is in.
            dev.step = CONFIG_STEP_DONE;
            bFailed = true;
        }
    }

    struct in_addr addr;
    addr.s_addr = handle;
    char ip[INET_ADDRSTRLEN] = { 0 };
    (void) inet_ntop( AF_INET, &addr, ip, sizeof( ip ) );

    if ( bFailed )
    {
        std::string detail = std::string( ip ) + " " + kStepNames[step] + " failed, status " +
                             std::to_string( status ) + ", ret_code " +
                             std::to_string( ( nullptr == pResponse ) ? 0 : pResponse->ret_code );
        Emit( LIDAR_DRIVER_EVENT_DEVICE_CONFIG_FAILED, detail );
    }
    else if ( bDone )
    {
        Emit( LIDAR_DRIVER_EVENT_DEVICE_STREAMING, ip );
    }
    else if ( bResend )
    {
        SendConfigStep( handle );
    }
}

template<typename RawPoint>
uint32_t LivoxDriver::Convert( const LivoxLidarEthernetPacket *pData, float scale,
                               uint16_t lines )
{
    uint32_t num = pData->dot_num;
    if ( num > LIVOX_MAX_POINTS_PER_PACKET )
    {
        num = LIVOX_MAX_POINTS_PER_PACKET;
    }

    // time_interval is in units of 0.1 us and spans the whole packet.
    uint64_t intervalNs = static_cast<uint64_t>( pData->time_interval ) * 100U;
    const RawPoint *pRaw = reinterpret_cast<const RawPoint *>( pData->data );
    for ( uint32_t i = 0; i < num; i++ )
    {
        RawPoint raw;
        std::memcpy( &raw, &pRaw[i], sizeof( raw ) );   // packed, may be unaligned
        LidarPoint_t &pt = m_scratch[i];
        pt.x = static_cast<float>( raw.x ) * scale;
        pt.y = static_cast<float>( raw.y ) * scale;
        pt.z = static_cast<float>( raw.z ) * scale;
        pt.intensity = static_cast<float>( raw.reflectivity );
        pt.ring = static_cast<uint16_t>( i % lines );   // as livox_ros_driver2
        pt.offsetNs = static_cast<uint32_t>( intervalNs * i / pData->dot_num );
    }
    return num;
}

void LivoxDriver::OnPointCloud( const uint32_t handle, const uint8_t devType,
                                LivoxLidarEthernetPacket *pData, void *pClientData )
{
    LivoxDriver *self = static_cast<LivoxDriver *>( pClientData );
    if ( ( nullptr != self ) && ( nullptr != pData ) && ( 0U != pData->dot_num ) )
    {
        self->HandlePacket( handle, devType, pData );
    }
}

void LivoxDriver::HandlePacket( uint32_t handle, uint8_t devType,
                                const LivoxLidarEthernetPacket *pData )
{
    LidarPacket_t packet;
    uint16_t lines = GetLineNumber( devType );

    if ( m_bFilterHandle && ( handle != m_lidarHandle ) )
    {
        return;
    }

    // Always the device clock. Unsynced, it counts from lidar power-on; the
    // node stamps frames with the host clock by default.
    std::memcpy( &packet.timestampNs, pData->timestamp, sizeof( packet.timestampNs ) );
    packet.bTimeSynced = ( LIVOX_TIMESTAMP_NO_SYNC != pData->time_type );
    packet.bFrameEnd = false;
    packet.pPoints = m_scratch.data();

    switch ( pData->data_type )
    {
        case kLivoxLidarCartesianCoordinateHighData:
            packet.numPoints =
                    Convert<LivoxLidarCartesianHighRawPoint>( pData, 0.001f, lines );   // mm -> m
            break;
        case kLivoxLidarCartesianCoordinateLowData:
            packet.numPoints =
                    Convert<LivoxLidarCartesianLowRawPoint>( pData, 0.01f, lines );   // cm -> m
            break;
        default:
            // Spherical and IMU data are not handled.
            return;
    }

    std::lock_guard<std::mutex> lock( m_cbLock );
    if ( m_packetCb )
    {
        m_packetCb( packet );
    }
}

}   // namespace

std::unique_ptr<ILidarDriver> CreateLivoxDriver()
{
    return std::unique_ptr<ILidarDriver>( new LivoxDriver() );
}

}   // namespace Library
}   // namespace QC
