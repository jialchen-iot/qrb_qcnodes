// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file MockXsensDevice.hpp
 * @brief A scripted stand-in for the Xsens MTi sensor, which the unit tests of the IMU node install
 * with SetDeviceFactory() so that they run on the host without a sensor and without XDA.
 *
 * The mock keeps the contract of XsensDevice: Stop() waits for the packet callback in flight, and
 * no callback is called after it returns. A node that stops the sensor while holding a lock the
 * packet callback takes therefore deadlocks the test, as it would deadlock with the sensor.
 *
 * What the test scripts and what the mock records live in a MockXsensState, which the test shares
 * with the device (the node owns the device, and destroys it).
 */

#ifndef QRB_QC_NODE_IMU_MOCK_XSENS_DEVICE_HPP
#define QRB_QC_NODE_IMU_MOCK_XSENS_DEVICE_HPP

#include "XsensIface.hpp"

#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

namespace QC
{
namespace test
{

struct MockXsensState
{
    /* Scripted by the test. */
    QCStatus_e openStatus = QC_STATUS_OK;
    std::string openErrors = "scripted open failure";
    QCStatus_e startStatus = QC_STATUS_OK;
    QCStatus_e stopStatus = QC_STATUS_OK;
    libs::XsensIface::XsensDeviceInfo_t info;

    /* Recorded by the mock. */
    libs::XsensIface::XsensOpenParams_t openParams;
    int openCount = 0;
    int startCount = 0;
    int stopCount = 0;
    int closeCount = 0;
    bool started = false;

    /**
     * @brief Delivers a packet from the calling thread, as the thread of the sensor would.
     * @return true if the sensor measured and the packet callback got it.
     */
    bool EmitPacket( const libs::XsensIface::XsensPacket_t &packet )
    {
        libs::XsensIface::PacketCallback_t onPacket;

        {
            std::lock_guard<std::mutex> guard( lock );
            if ( started )
            {
                onPacket = m_onPacket;
                m_inFlight++;
            }
        }

        if ( nullptr != onPacket )
        {
            onPacket( packet );
            {
                std::lock_guard<std::mutex> guard( lock );
                m_inFlight--;
            }
            m_idle.notify_all();
        }

        return nullptr != onPacket;
    }

    /** @brief Delivers an error, like EmitPacket(). */
    bool EmitError( const std::string &text )
    {
        libs::XsensIface::ErrorCallback_t onError;

        {
            std::lock_guard<std::mutex> guard( lock );
            if ( started )
            {
                onError = m_onError;
                m_inFlight++;
            }
        }

        if ( nullptr != onError )
        {
            onError( text );
            {
                std::lock_guard<std::mutex> guard( lock );
                m_inFlight--;
            }
            m_idle.notify_all();
        }

        return nullptr != onError;
    }

    /**
     * @brief Calls the packet callback of the last Start() even though the sensor was stopped
     * since: what a sensor that breaks its contract does. The node must ignore the packet.
     */
    void EmitStalePacket( const libs::XsensIface::XsensPacket_t &packet )
    {
        libs::XsensIface::PacketCallback_t onPacket;

        {
            std::lock_guard<std::mutex> guard( lock );
            onPacket = m_stalePacketCallback;
        }
        if ( nullptr != onPacket )
        {
            onPacket( packet );
        }
    }

    std::mutex lock;
    std::condition_variable m_idle;
    int m_inFlight = 0;
    libs::XsensIface::PacketCallback_t m_onPacket;
    libs::XsensIface::ErrorCallback_t m_onError;
    libs::XsensIface::PacketCallback_t m_stalePacketCallback;
};

class MockXsensDevice final : public libs::XsensIface::XsensDevice
{
public:
    explicit MockXsensDevice( std::shared_ptr<MockXsensState> state )
        : m_state( std::move( state ) )
    {}

    QCStatus_e Open( const libs::XsensIface::XsensOpenParams_t &params,
                     libs::XsensIface::XsensDeviceInfo_t &info, std::string &errors ) override
    {
        std::lock_guard<std::mutex> guard( m_state->lock );
        m_state->openCount++;
        m_state->openParams = params;
        info = m_state->info;
        errors = ( QC_STATUS_OK == m_state->openStatus ) ? "" : m_state->openErrors;
        return m_state->openStatus;
    }

    QCStatus_e Start( libs::XsensIface::PacketCallback_t onPacket,
                      libs::XsensIface::ErrorCallback_t onError, std::string &errors ) override
    {
        std::lock_guard<std::mutex> guard( m_state->lock );
        m_state->startCount++;
        errors = ( QC_STATUS_OK == m_state->startStatus ) ? "" : "scripted start failure";
        if ( QC_STATUS_OK == m_state->startStatus )
        {
            m_state->m_onPacket = onPacket;
            m_state->m_onError = std::move( onError );
            m_state->m_stalePacketCallback = std::move( onPacket );
            m_state->started = true;
        }
        return m_state->startStatus;
    }

    QCStatus_e Stop() override
    {
        std::unique_lock<std::mutex> guard( m_state->lock );
        m_state->stopCount++;
        // The contract: no callback is running, and none follows, when Stop() returns.
        m_state->started = false;
        m_state->m_idle.wait( guard, [this]() { return 0 == m_state->m_inFlight; } );
        m_state->m_onPacket = nullptr;
        m_state->m_onError = nullptr;
        return m_state->stopStatus;
    }

    void Close() override
    {
        std::lock_guard<std::mutex> guard( m_state->lock );
        m_state->closeCount++;
    }

private:
    std::shared_ptr<MockXsensState> m_state;
};

/**
 * @brief Installs a MockXsensState as the sensor of the IMU nodes created while it lives, and puts
 * the XDA device back when it goes away.
 */
class ScopedMockSensor
{
public:
    ScopedMockSensor() : m_state( std::make_shared<MockXsensState>() )
    {
        m_state->info.port = "/dev/ttyMOCK0";
        m_state->info.baudrate = 921600;
        m_state->info.deviceId = "0080021A2B";
        m_state->info.productCode = "MTI-MOCK";
        m_state->info.firmware = "1.2.3";

        std::shared_ptr<MockXsensState> state = m_state;
        libs::XsensIface::SetDeviceFactory(
                [state]() -> std::unique_ptr<libs::XsensIface::XsensDevice> {
                    return std::make_unique<MockXsensDevice>( state );
                } );
    }

    ~ScopedMockSensor() { libs::XsensIface::SetDeviceFactory( nullptr ); }

    ScopedMockSensor( const ScopedMockSensor & ) = delete;
    ScopedMockSensor &operator=( const ScopedMockSensor & ) = delete;

    MockXsensState *operator->() { return m_state.get(); }
    MockXsensState &State() { return *m_state; }

private:
    std::shared_ptr<MockXsensState> m_state;
};

}   // namespace test
}   // namespace QC

#endif   // QRB_QC_NODE_IMU_MOCK_XSENS_DEVICE_HPP
