// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file SampleRobotBaseControl.cpp
 * @brief Keyboard teleoperation for the RobotBase sample, runnable with QCNodeSampleApp
 *        (-t RobotBaseControl).
 *
 * It reads keys from the terminal and publishes velocity commands (a RobotBaseFrameRef_t holding
 * a TwistDescriptor_t) on cmd_vel_topic, for SampleRobotBase (-t RobotBase, with the same
 * cmd_vel_topic) to pass to the node.
 *
 *   i : forward     (linear.x  = +linear_speed)
 *   , : backward    (linear.x  = -linear_speed)
 *   j : turn left   (angular.z = +angular_speed)
 *   l : turn right  (angular.z = -angular_speed)
 *   k : stop        (all zero)
 *
 * A terminal reports no key release, only the repeat of a key that is held. So a command is sent
 * at cmd_rate while its key keeps arriving, and stops hold_timeout_ms after the last one; then one
 * zero command is sent, so that the robot stops rather than going on with the last command.
 * Keep hold_timeout_ms above the repeat delay of the terminal (often 250-600 ms) for a smooth
 * start, or the robot pauses between the first key and the repeat. One key at a time: a terminal
 * repeats only the last key pressed, so there is no forward and turn at once.
 *
 * Start this sample after the RobotBase sample (-n order), so that it stops first and its final
 * zero command still reaches the node.
 *
 * Example:
 *   QCNodeSampleApp -n base -t RobotBase -n ctl -t RobotBaseControl
 *
 * Attributes:
 *   cmd_vel_topic   : (optional) the topic to publish the velocity commands on, default
 *                     /base/cmd_vel
 *   linear_speed    : (optional) speed of i and , in m/s, default 0.2
 *   angular_speed   : (optional) speed of j and l in rad/s, default 0.3
 *   cmd_rate        : (optional) rate to send the command of a held key in Hz, default 20
 *   hold_timeout_ms : (optional) a key counts as held this long after its last arrival,
 *                     default 500, as teleop_twist_keyboard
 */

#include "QC/sample/DataBroker.hpp"
#include "QC/sample/SampleIF.hpp"
#include "QRB/Memory/Geometry/TwistDescriptor.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <memory>
#include <thread>

#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace QC
{
namespace sample
{

/**
 * @brief The message type of the RobotBase samples on the DataBroker topics. A copy of the one in
 *        SampleRobotBase.cpp: the topics are typed, so keep the two definitions identical.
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

class SampleRobotBaseControl : public SampleIF
{
public:
    SampleRobotBaseControl() = default;
    ~SampleRobotBaseControl() { RestoreTerminal(); }

    QCStatus_e Init( std::string name, SampleConfig_t &config ) override;
    QCStatus_e Start() override;
    QCStatus_e Stop() override;
    QCStatus_e Deinit() override;

private:
    /** @brief A velocity command: m/s along x, rad/s around z. */
    typedef struct
    {
        double linear;
        double angular;
    } Cmd_t;

    bool KeyToCmd( char key, Cmd_t &cmd ) const;
    QCStatus_e PublishCmd( const Cmd_t &cmd );
    QCStatus_e EnterRawMode();
    void RestoreTerminal();
    void ThreadMain();

private:
    DataPublisher<RobotBaseFrameRef_t> m_pub;
    std::string m_topic;
    double m_linearSpeed = 0.2;
    double m_angularSpeed = 0.3;
    uint32_t m_cmdRate = 20;
    uint32_t m_holdTimeoutMs = 500;

    std::thread m_thread;
    std::atomic<bool> m_stop{ false };
    std::atomic<uint64_t> m_errors{ 0 };

    struct termios m_savedTermios;
    bool m_rawMode = false;
};

QCStatus_e SampleRobotBaseControl::Init( std::string name, SampleConfig_t &config )
{
    QCStatus_e ret = SampleIF::Init( name );

    if ( QC_STATUS_OK == ret )
    {
        m_topic = Get( config, "cmd_vel_topic", "/base/cmd_vel" );
        m_linearSpeed = Get( config, "linear_speed", 0.2f );
        m_angularSpeed = Get( config, "angular_speed", 0.3f );
        m_cmdRate = Get( config, "cmd_rate", (uint32_t) 20 );
        m_holdTimeoutMs = Get( config, "hold_timeout_ms", (uint32_t) 500 );
        if ( ( 0 == m_cmdRate ) || ( m_linearSpeed < 0.0 ) || ( m_angularSpeed < 0.0 ) )
        {
            QC_ERROR( "cmd_rate must not be 0, linear_speed and angular_speed not negative" );
            ret = QC_STATUS_BAD_ARGUMENTS;
        }
    }

    if ( ( QC_STATUS_OK == ret ) && ( 0 == isatty( STDIN_FILENO ) ) )
    {
        QC_ERROR( "stdin is not a terminal, run QCNodeSampleApp from an interactive shell" );
        ret = QC_STATUS_BAD_STATE;
    }

    if ( QC_STATUS_OK == ret )
    {
        ret = m_pub.Init( name, m_topic );
    }

    return ret;
}

bool SampleRobotBaseControl::KeyToCmd( char key, Cmd_t &cmd ) const
{
    switch ( std::tolower( static_cast<unsigned char>( key ) ) )
    {
        case 'i':
            cmd = { m_linearSpeed, 0.0 };
            return true;
        case ',':
            cmd = { -m_linearSpeed, 0.0 };
            return true;
        case 'j':
            cmd = { 0.0, m_angularSpeed };
            return true;
        case 'l':
            cmd = { 0.0, -m_angularSpeed };
            return true;
        case 'k':
            cmd = { 0.0, 0.0 };
            return true;
        default:
            return false;
    }
}

QCStatus_e SampleRobotBaseControl::PublishCmd( const Cmd_t &cmd )
{
    auto twist = std::make_unique<QRB::Memory::TwistDescriptor_t>();
    struct timespec ts;
    clock_gettime( CLOCK_MONOTONIC, &ts );
    twist->timestampNs = static_cast<uint64_t>( ts.tv_sec ) * 1000000000ULL + ts.tv_nsec;
    twist->twist.linear.x = cmd.linear;
    twist->twist.angular.z = cmd.angular;

    RobotBaseFrameRef_t frame = std::make_shared<RobotBaseFrame>( std::move( twist ) );
    QCStatus_e ret = m_pub.Publish( frame );
    if ( QC_STATUS_OK != ret )
    {
        m_errors++;
    }
    return ret;
}

/** One key at a time, no echo; Ctrl-C still raises SIGINT, which the sample app handles. */
QCStatus_e SampleRobotBaseControl::EnterRawMode()
{
    if ( 0 != tcgetattr( STDIN_FILENO, &m_savedTermios ) )
    {
        QC_ERROR( "tcgetattr failed" );
        return QC_STATUS_FAIL;
    }
    struct termios raw = m_savedTermios;
    raw.c_lflag &= ~( ICANON | ECHO );
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    if ( 0 != tcsetattr( STDIN_FILENO, TCSANOW, &raw ) )
    {
        QC_ERROR( "tcsetattr failed" );
        return QC_STATUS_FAIL;
    }
    m_rawMode = true;
    // Keys typed before this point must not drive the robot.
    (void) tcflush( STDIN_FILENO, TCIFLUSH );
    return QC_STATUS_OK;
}

void SampleRobotBaseControl::RestoreTerminal()
{
    if ( m_rawMode )
    {
        (void) tcsetattr( STDIN_FILENO, TCSANOW, &m_savedTermios );
        m_rawMode = false;
    }
}

void SampleRobotBaseControl::ThreadMain()
{
    using Clock = std::chrono::steady_clock;
    const auto period = std::chrono::nanoseconds( 1000000000ULL / m_cmdRate );
    const auto hold = std::chrono::milliseconds( m_holdTimeoutMs );
    const Cmd_t zero = { 0.0, 0.0 };

    Cmd_t cmd = zero;
    Clock::time_point lastKey;
    bool active = false;   // a key is held: its command is being sent
    bool stdinOpen = true;
    auto next = Clock::now();

    while ( false == m_stop )
    {
        auto now = Clock::now();
        int waitMs = 0;
        if ( next > now )
        {
            waitMs = static_cast<int>(
                    std::chrono::duration_cast<std::chrono::milliseconds>( next - now ).count() +
                    1 );
        }
        // A negative fd is ignored by poll(): after EOF, this just waits for the next tick.
        struct pollfd pfd = { stdinOpen ? STDIN_FILENO : -1, POLLIN, 0 };
        int n = poll( &pfd, 1, waitMs );

        if ( ( n > 0 ) && ( 0 != ( pfd.revents & ( POLLIN | POLLHUP ) ) ) )
        {
            char keys[32];
            ssize_t len = read( STDIN_FILENO, keys, sizeof( keys ) );
            if ( len <= 0 )
            {
                stdinOpen = false;
            }
            bool changed = false;
            for ( ssize_t i = 0; i < len; i++ )
            {
                Cmd_t c;
                if ( KeyToCmd( keys[i], c ) )
                {
                    changed = changed || !active || ( c.linear != cmd.linear ) ||
                              ( c.angular != cmd.angular );
                    cmd = c;
                    lastKey = Clock::now();
                    active = true;
                }
            }
            if ( changed )
            {
                // Do not wait for the next tick: the new command goes out now.
                QC_INFO( "linear %.2f m/s, angular %.2f rad/s", cmd.linear, cmd.angular );
                (void) PublishCmd( cmd );
                next = Clock::now() + period;
            }
        }

        now = Clock::now();
        if ( now >= next )
        {
            if ( active )
            {
                if ( ( now - lastKey ) <= hold )
                {
                    (void) PublishCmd( cmd );
                }
                else
                {
                    // Released: stop the robot once, then stay silent.
                    active = false;
                    cmd = zero;
                    QC_INFO( "released, stop" );
                    (void) PublishCmd( zero );
                }
            }
            next += period;
            if ( next < now )
            {
                next = now + period;   // after a stall, no burst of catch-up ticks
            }
        }
    }
}

QCStatus_e SampleRobotBaseControl::Start()
{
    QCStatus_e ret = EnterRawMode();

    if ( QC_STATUS_OK == ret )
    {
        QC_INFO(
                "keyboard control on %s: i forward, , backward, j turn left, l turn right, "
                "k stop; hold a key to move, release to stop (linear %.2f m/s, angular %.2f rad/s)",
                m_topic.c_str(), m_linearSpeed, m_angularSpeed );
        m_stop = false;
        m_thread = std::thread( &SampleRobotBaseControl::ThreadMain, this );
    }

    return ret;
}

QCStatus_e SampleRobotBaseControl::Stop()
{
    m_stop = true;
    if ( m_thread.joinable() )
    {
        m_thread.join();
    }
    RestoreTerminal();

    // Whatever was sent last, the robot must not be left moving.
    (void) PublishCmd( { 0.0, 0.0 } );

    QCStatus_e ret = QC_STATUS_OK;
    if ( 0 != m_errors )
    {
        QC_ERROR( "%llu velocity commands failed to publish",
                  (unsigned long long) m_errors.load() );
        ret = QC_STATUS_FAIL;
    }
    return ret;
}

QCStatus_e SampleRobotBaseControl::Deinit()
{
    RestoreTerminal();
    return QC_STATUS_OK;
}

REGISTER_SAMPLE( RobotBaseControl, SampleRobotBaseControl );

}   // namespace sample
}   // namespace QC
