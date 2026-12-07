// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_QC_TEST_FAKE_LIDAR_DRIVER_HPP
#define QRB_QC_TEST_FAKE_LIDAR_DRIVER_HPP

#include "ILidarDriver.hpp"

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace QC
{
namespace test
{

/**
 * @brief State shared between a test and the FakeLidarDriver the node owns.
 *
 * The node creates the driver through its factory and owns it, so the test
 * keeps this shared state to steer the fake and to push packets through it.
 */
struct FakeLidarState
{
    QCStatus_e initResult = QC_STATUS_OK;
    QCStatus_e startResult = QC_STATUS_OK;
    bool bFrameBoundary = false;

    int createCalls = 0;
    int initCalls = 0;
    int startCalls = 0;
    int stopCalls = 0;
    int uninitCalls = 0;
    std::string requestedDriver;
    std::string driverConfig;

    Library::ILidarDriver::PacketCallback_t packetCb;
    Library::ILidarDriver::EventCallback_t eventCb;
    Library::ILidarDriver::ImuCallback_t imuCb;
    /** @brief Called after each Feed() / FeedImu(), e.g. to wait for the node's delivery
     *  thread; none to return at once. */
    std::function<void()> afterFeed;

    /** @brief Deliver one packet as the driver thread would. */
    void Feed( uint64_t timestampNs, const std::vector<Library::LidarPoint_t> &points,
               bool bTimeSynced = true, bool bFrameEnd = false )
    {
        Library::LidarPacket_t packet;
        packet.timestampNs = timestampNs;
        packet.bTimeSynced = bTimeSynced;
        packet.bFrameEnd = bFrameEnd;
        packet.numPoints = static_cast<uint32_t>( points.size() );
        packet.pPoints = points.data();
        if ( packetCb )
        {
            packetCb( packet );
        }
        if ( afterFeed )
        {
            afterFeed();
        }
    }

    /** @brief Deliver one IMU sample as the driver thread would. */
    void FeedImu( uint64_t timestampNs, float gyroZ = 0.0f, float accZ = 1.0f,
                  bool bTimeSynced = true )
    {
        Library::LidarImuSample_t sample = {};
        sample.timestampNs = timestampNs;
        sample.bTimeSynced = bTimeSynced;
        sample.gyroZ = gyroZ;
        sample.accZ = accZ;
        if ( imuCb )
        {
            imuCb( sample );
        }
        if ( afterFeed )
        {
            afterFeed();
        }
    }

    /** @brief Report a device event as the driver thread would. */
    void Event( Library::LidarDriverEvent_e event, const char *detail = "fake" )
    {
        if ( eventCb )
        {
            eventCb( event, detail );
        }
    }
};

class FakeLidarDriver : public Library::ILidarDriver
{
public:
    explicit FakeLidarDriver( std::shared_ptr<FakeLidarState> pState ) : m_pState( pState ) {}

    QCStatus_e Init( const std::string &driverConfigJson, std::string &errors ) override
    {
        m_pState->initCalls++;
        m_pState->driverConfig = driverConfigJson;
        if ( QC_STATUS_OK != m_pState->initResult )
        {
            errors += "fake init failure, ";
        }
        return m_pState->initResult;
    }

    void SetPacketCallback( PacketCallback_t callback ) override
    {
        m_pState->packetCb = std::move( callback );
    }

    void SetEventCallback( EventCallback_t callback ) override
    {
        m_pState->eventCb = std::move( callback );
    }

    void SetImuCallback( ImuCallback_t callback ) override
    {
        m_pState->imuCb = std::move( callback );
    }

    bool HasFrameBoundary() const override { return m_pState->bFrameBoundary; }

    QCStatus_e Start() override
    {
        m_pState->startCalls++;
        return m_pState->startResult;
    }

    QCStatus_e Stop() override
    {
        m_pState->stopCalls++;
        return QC_STATUS_OK;
    }

    void Uninit() override { m_pState->uninitCalls++; }

private:
    std::shared_ptr<FakeLidarState> m_pState;
};

/** @brief A Lidar::DriverFactory_t that only knows the "fake" driver. */
inline std::function<std::unique_ptr<Library::ILidarDriver>( const std::string & )>
MakeFakeFactory( std::shared_ptr<FakeLidarState> pState )
{
    return [pState]( const std::string &driver ) -> std::unique_ptr<Library::ILidarDriver> {
        pState->createCalls++;
        pState->requestedDriver = driver;
        if ( "fake" != driver )
        {
            return nullptr;
        }
        return std::unique_ptr<Library::ILidarDriver>( new FakeLidarDriver( pState ) );
    };
}

}   // namespace test
}   // namespace QC

#endif   // QRB_QC_TEST_FAKE_LIDAR_DRIVER_HPP
