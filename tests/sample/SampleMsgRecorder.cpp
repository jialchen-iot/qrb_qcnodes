// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file SampleMsgRecorder.cpp
 * @brief Echo and dump the messages of the RobotBase samples, runnable with QCNodeSampleApp
 *        (-t MsgRecorder).
 *
 * It subscribes to topics of RobotBaseFrameRef_t, the message type of SampleRobotBase (its
 * outputs) and SampleRobotBaseControl (cmd_vel), and writes each message as text, one block per
 * message, in the style of `ros2 topic echo`:
 *
 *   --- /base/battery_state  battery_state  seq 12
 *   timestamp_ns: 1764571234567890123
 *   frame_id: base_link
 *   voltage: 48.10
 *   ...
 *
 * Known descriptors, by their dynamic type: TwistDescriptor_t, OdometryDescriptor_t,
 * BatteryStateDescriptor_t, TFMessageDescriptor_t and the three of QRB::Memory::Vendor::Agilex
 * (RangerSystemStateDescriptor_t, RangerMotionStateDescriptor_t,
 * RangerActuatorStateArrayDescriptor_t). Any other descriptor is shown with its name and size.
 *
 * Only the RobotBaseFrameRef_t topics can be seen: a DataBroker topic is typed, so a topic of
 * another message type (DataFrames_t, ...) is a different topic even under the same name.
 *
 * The message is formatted and let go right away, so that it does not keep a frame buffer of the
 * RobotBase node. Echo is limited by rate, the extra messages are dropped, not queued; dump is not
 * limited, it writes every message.
 *
 * Dump writes one CSV file per topic, /tmp/<name>_<topic>.csv with the "/" of the topic as "_",
 * e.g. /tmp/rec_base_odom.csv, for a spreadsheet or pandas. The columns depend on the descriptor
 * type and the header is written with the first message. One row per message, except where a
 * message holds several elements: tf has one row per transform, actuator_state one per actuator;
 * the seq column tells which message a row belongs to. A value that is not given (NaN, the
 * steering angle and wheel speed of actuators 4 to 7) is empty. A descriptor this sample does not
 * know is not dumped.
 *
 * Attributes:
 *   topic : (required) the topics to record, comma separated, e.g. /base/odom,/base/battery_state
 *   mode  : (optional) echo (log each message, default), dump (write the CSV files), or both
 *   rate  : (optional) echo at most that many messages per second and topic, 0 for all, default
 *           1. It does not limit dump, which writes every message.
 */

#include "QC/sample/DataBroker.hpp"
#include "QC/sample/SampleIF.hpp"
#include "QRB/Memory/Geometry/TFMessageDescriptor.hpp"
#include "QRB/Memory/Geometry/TwistDescriptor.hpp"
#include "QRB/Memory/Navigation/OdometryDescriptor.hpp"
#include "QRB/Memory/Sensor/BatteryStateDescriptor.hpp"
#include "QRB/Memory/Vendor/Agilex/ActuatorStateArrayDescriptor.hpp"
#include "QRB/Memory/Vendor/Agilex/MotionStateDescriptor.hpp"
#include "QRB/Memory/Vendor/Agilex/SystemStateDescriptor.hpp"

#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <memory>
#include <sstream>
#include <thread>

namespace QC
{
namespace sample
{

/**
 * @brief The message type of the RobotBase samples on the DataBroker topics. A copy of the one in
 *        SampleRobotBase.cpp: the topics are typed, so keep the definitions identical.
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

namespace
{

using namespace QRB::Memory;
using namespace QRB::Memory::Vendor::Agilex;

void Appendf( std::string &out, const char *format, ... )
        __attribute__( ( format( printf, 2, 3 ) ) );
void Appendf( std::string &out, const char *format, ... )
{
    char text[256];
    va_list args;
    va_start( args, format );
    int len = vsnprintf( text, sizeof( text ), format, args );
    va_end( args );
    if ( len > 0 )
    {
        out.append( text, std::min<size_t>( len, sizeof( text ) - 1 ) );
    }
}

const char *VehicleStateName( uint8_t v )
{
    switch ( v )
    {
        case QRB_RANGER_VEHICLE_STATE_NORMAL:
            return "NORMAL";
        case QRB_RANGER_VEHICLE_STATE_ESTOP:
            return "ESTOP";
        case QRB_RANGER_VEHICLE_STATE_EXCEPTION:
            return "EXCEPTION";
        default:
            return "?";
    }
}

const char *ControlModeName( uint8_t v )
{
    switch ( v )
    {
        case QRB_RANGER_CONTROL_MODE_RC:
            return "RC";
        case QRB_RANGER_CONTROL_MODE_CAN:
            return "CAN";
        default:
            return "?";
    }
}

const char *MotionModeName( uint8_t v )
{
    switch ( v )
    {
        case QRB_RANGER_MOTION_MODE_DUAL_ACKERMAN:
            return "DUAL_ACKERMAN";
        case QRB_RANGER_MOTION_MODE_PARALLEL:
            return "PARALLEL";
        case QRB_RANGER_MOTION_MODE_SPINNING:
            return "SPINNING";
        case QRB_RANGER_MOTION_MODE_SIDE_SLIP:
            return "SIDE_SLIP";
        default:
            return "?";
    }
}

const char *SupplyStatusName( int v )
{
    switch ( v )
    {
        case QRB_POWER_SUPPLY_STATUS_CHARGING:
            return "CHARGING";
        case QRB_POWER_SUPPLY_STATUS_DISCHARGING:
            return "DISCHARGING";
        case QRB_POWER_SUPPLY_STATUS_NOT_CHARGING:
            return "NOT_CHARGING";
        case QRB_POWER_SUPPLY_STATUS_FULL:
            return "FULL";
        default:
            return "UNKNOWN";
    }
}

void FormatTwist( std::string &out, const Twist_t &t, const char *indent )
{
    Appendf( out, "%slinear:  [%.4f, %.4f, %.4f]\n", indent, t.linear.x, t.linear.y, t.linear.z );
    Appendf( out, "%sangular: [%.4f, %.4f, %.4f]\n", indent, t.angular.x, t.angular.y,
             t.angular.z );
}

void FormatPose( std::string &out, const Pose_t &p, const char *indent )
{
    double yaw = 2.0 * std::atan2( p.orientation.z, p.orientation.w );
    Appendf( out, "%sposition:    [%.4f, %.4f, %.4f]\n", indent, p.position.x, p.position.y,
             p.position.z );
    Appendf( out, "%sorientation: [%.4f, %.4f, %.4f, %.4f]  (yaw %.4f rad)\n", indent,
             p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w, yaw );
}

}   // namespace

/**
 * @brief The text of one descriptor, the YAML-like body of a message. Known descriptors are shown
 *        field by field, any other by its name, type and size.
 * @return the text, and in @p kind the short name of the descriptor type
 */
std::string FormatRobotBaseDescriptor( Memory::QCBufferDescriptorBase_t &desc, std::string &kind )
{
    std::string out;

    if ( auto *p = dynamic_cast<TwistDescriptor_t *>( &desc ) )
    {
        kind = "twist";
        Appendf( out, "timestamp_ns: %llu\n", (unsigned long long) p->timestampNs );
        Appendf( out, "frame_id: %s\n", p->frameId.CStr() );
        FormatTwist( out, p->twist, "" );
    }
    else if ( auto *p = dynamic_cast<OdometryDescriptor_t *>( &desc ) )
    {
        kind = "odometry";
        Appendf( out, "timestamp_ns: %llu\n", (unsigned long long) p->timestampNs );
        Appendf( out, "frame_id: %s\n", p->frameId.CStr() );
        Appendf( out, "child_frame_id: %s\n", p->childFrameId.CStr() );
        out += "pose:\n";
        FormatPose( out, p->poseWithCovariance.pose, "  " );
        out += "twist:\n";
        FormatTwist( out, p->twistWithCovariance.twist, "  " );
    }
    else if ( auto *p = dynamic_cast<BatteryStateDescriptor_t *>( &desc ) )
    {
        kind = "battery_state";
        const BatteryState_t &b = p->state;
        Appendf( out, "timestamp_ns: %llu\n", (unsigned long long) p->timestampNs );
        Appendf( out, "frame_id: %s\n", p->frameId.CStr() );
        Appendf( out, "voltage: %.2f V\n", b.voltage );
        Appendf( out, "current: %.2f A\n", b.current );
        Appendf( out, "temperature: %.1f C\n", b.temperature );
        Appendf( out, "percentage: %.0f %%\n", b.percentage );
        Appendf( out, "power_supply_status: %s\n", SupplyStatusName( b.powerSupplyStatus ) );
        Appendf( out, "present: %s\n", b.present ? "true" : "false" );
    }
    else if ( auto *p = dynamic_cast<TFMessageDescriptor_t *>( &desc ) )
    {
        kind = "tf";
        Appendf( out, "transforms: %u\n", p->transformCount );
        for ( uint32_t i = 0; i < p->transformCount; i++ )
        {
            const TransformStamped_t *t = p->GetTransformPtr( i );
            if ( nullptr == t )
            {
                break;
            }
            Appendf( out, "- [%u] %s -> %s  timestamp_ns: %llu\n", i, t->frameId.CStr(),
                     t->childFrameId.CStr(), (unsigned long long) t->timestampNs );
            Appendf( out, "    translation: [%.4f, %.4f, %.4f]\n", t->transform.translation.x,
                     t->transform.translation.y, t->transform.translation.z );
            Appendf( out, "    rotation:    [%.4f, %.4f, %.4f, %.4f]\n", t->transform.rotation.x,
                     t->transform.rotation.y, t->transform.rotation.z, t->transform.rotation.w );
        }
    }
    else if ( auto *p = dynamic_cast<RangerSystemStateDescriptor_t *>( &desc ) )
    {
        kind = "system_state";
        Appendf( out, "timestamp_ns: %llu\n", (unsigned long long) p->timestampNs );
        Appendf( out, "vehicle_state: %u (%s)\n", p->vehicleState,
                 VehicleStateName( p->vehicleState ) );
        Appendf( out, "control_mode: %u (%s)\n", p->controlMode,
                 ControlModeName( p->controlMode ) );
        Appendf( out, "error_code: 0x%04x\n", p->errorCode );
        Appendf( out, "battery_voltage: %.2f V\n", p->batteryVoltage );
        Appendf( out, "motion_mode: %u (%s)\n", p->motionMode, MotionModeName( p->motionMode ) );
    }
    else if ( auto *p = dynamic_cast<RangerMotionStateDescriptor_t *>( &desc ) )
    {
        kind = "motion_state";
        Appendf( out, "timestamp_ns: %llu\n", (unsigned long long) p->timestampNs );
        Appendf( out, "motion_mode: %u (%s)\n", p->motionMode, MotionModeName( p->motionMode ) );
    }
    else if ( auto *p = dynamic_cast<RangerActuatorStateArrayDescriptor_t *>( &desc ) )
    {
        kind = "actuator_state";
        Appendf( out, "timestamp_ns: %llu\n", (unsigned long long) p->timestampNs );
        Appendf( out, "states: %u\n", p->stateCount );
        // The steering angle and the wheel speed are only given for the first four actuators.
        const uint32_t count = std::min<uint32_t>( p->stateCount, p->states.size() );
        for ( uint32_t i = 0; i < count; i++ )
        {
            const RangerActuatorState_t &s = p->states[i];
            Appendf( out,
                     "- [%u] driver: %.2f V, %.1f C, motor %.1f C, state 0x%02x | motor: %d rpm, "
                     "%.2f A, pulse %d",
                     s.id, s.driver.driverVoltage, s.driver.driverTemperature,
                     s.driver.motorTemperature, s.driver.driverState, s.motor.rpm, s.motor.current,
                     s.motor.pulseCount );
            if ( i < 4 )
            {
                Appendf( out, ", angle %.3f rad, speed %.3f m/s", s.motor.motorAngles,
                         s.motor.motorSpeeds );
            }
            out += "\n";
        }
    }
    else
    {
        kind = "unknown";
        Appendf( out, "name: %s\n", desc.name.CStr() );
        Appendf( out, "size: %zu\n", desc.GetDataSize() );
        out += "(a descriptor this sample does not know, not shown)\n";
    }
    return out;
}

namespace
{

/** @brief A number, empty when it is not one (NaN, infinity): empty cells filter and plot clean. */
void AppendNum( std::string &out, double v, int precision )
{
    if ( std::isfinite( v ) )
    {
        Appendf( out, "%.*g", precision, v );
    }
}

/** @brief A text cell, quoted when it holds a comma, a quote or a line break. */
void AppendText( std::string &out, const char *text )
{
    std::string cell = text;
    if ( std::string::npos == cell.find_first_of( ",\"\r\n" ) )
    {
        out += cell;
        return;
    }
    out += '"';
    for ( char c : cell )
    {
        if ( '"' == c )
        {
            out += '"';
        }
        out += c;
    }
    out += '"';
}

}   // namespace

/**
 * @brief The CSV of one descriptor: the header and the rows, each row ending with a line break.
 * @param[in] seq The number of the message on its topic, the first column of every row.
 * @return false for a descriptor this sample does not know
 */
bool FormatRobotBaseCsv( Memory::QCBufferDescriptorBase_t &desc, uint64_t seq, std::string &kind,
                         std::string &header, std::string &rows )
{
    header.clear();
    rows.clear();
    const unsigned long long n = seq;

    if ( auto *p = dynamic_cast<TwistDescriptor_t *>( &desc ) )
    {
        kind = "twist";
        header = "seq,timestamp_ns,frame_id,linear_x,linear_y,linear_z,angular_x,angular_y,"
                 "angular_z\n";
        Appendf( rows, "%llu,%llu,", n, (unsigned long long) p->timestampNs );
        AppendText( rows, p->frameId.CStr() );
        const Twist_t &t = p->twist;
        const double v[] = { t.linear.x,  t.linear.y,  t.linear.z,
                             t.angular.x, t.angular.y, t.angular.z };
        for ( double x : v )
        {
            rows += ',';
            AppendNum( rows, x, 9 );
        }
        rows += '\n';
    }
    else if ( auto *p = dynamic_cast<OdometryDescriptor_t *>( &desc ) )
    {
        kind = "odometry";
        header = "seq,timestamp_ns,frame_id,child_frame_id,pos_x,pos_y,pos_z,quat_x,quat_y,quat_z,"
                 "quat_w,yaw,linear_x,linear_y,linear_z,angular_x,angular_y,angular_z\n";
        const Pose_t &pose = p->poseWithCovariance.pose;
        const Twist_t &t = p->twistWithCovariance.twist;
        Appendf( rows, "%llu,%llu,", n, (unsigned long long) p->timestampNs );
        AppendText( rows, p->frameId.CStr() );
        rows += ',';
        AppendText( rows, p->childFrameId.CStr() );
        const double v[] = {
                pose.position.x,    pose.position.y,
                pose.position.z,    pose.orientation.x,
                pose.orientation.y, pose.orientation.z,
                pose.orientation.w, 2.0 * std::atan2( pose.orientation.z, pose.orientation.w ),
                t.linear.x,         t.linear.y,
                t.linear.z,         t.angular.x,
                t.angular.y,        t.angular.z };
        for ( double x : v )
        {
            rows += ',';
            AppendNum( rows, x, 9 );
        }
        rows += '\n';
    }
    else if ( auto *p = dynamic_cast<BatteryStateDescriptor_t *>( &desc ) )
    {
        kind = "battery_state";
        header = "seq,timestamp_ns,frame_id,voltage_v,current_a,temperature_c,percentage,"
                 "power_supply_status,present\n";
        const BatteryState_t &b = p->state;
        Appendf( rows, "%llu,%llu,", n, (unsigned long long) p->timestampNs );
        AppendText( rows, p->frameId.CStr() );
        const double v[] = { b.voltage, b.current, b.temperature, b.percentage };
        for ( double x : v )
        {
            rows += ',';
            AppendNum( rows, x, 6 );
        }
        Appendf( rows, ",%s,%d\n", SupplyStatusName( b.powerSupplyStatus ), b.present ? 1 : 0 );
    }
    else if ( auto *p = dynamic_cast<TFMessageDescriptor_t *>( &desc ) )
    {
        kind = "tf";
        header = "seq,timestamp_ns,index,frame_id,child_frame_id,tx,ty,tz,qx,qy,qz,qw\n";
        for ( uint32_t i = 0; i < p->transformCount; i++ )
        {
            const TransformStamped_t *t = p->GetTransformPtr( i );
            if ( nullptr == t )
            {
                break;
            }
            Appendf( rows, "%llu,%llu,%u,", n, (unsigned long long) t->timestampNs, i );
            AppendText( rows, t->frameId.CStr() );
            rows += ',';
            AppendText( rows, t->childFrameId.CStr() );
            const double v[] = { t->transform.translation.x, t->transform.translation.y,
                                 t->transform.translation.z, t->transform.rotation.x,
                                 t->transform.rotation.y,    t->transform.rotation.z,
                                 t->transform.rotation.w };
            for ( double x : v )
            {
                rows += ',';
                AppendNum( rows, x, 9 );
            }
            rows += '\n';
        }
    }
    else if ( auto *p = dynamic_cast<RangerSystemStateDescriptor_t *>( &desc ) )
    {
        kind = "system_state";
        header = "seq,timestamp_ns,vehicle_state,vehicle_state_name,control_mode,"
                 "control_mode_name,error_code,battery_voltage_v,motion_mode,motion_mode_name\n";
        Appendf( rows, "%llu,%llu,%u,%s,%u,%s,%u,", n, (unsigned long long) p->timestampNs,
                 p->vehicleState, VehicleStateName( p->vehicleState ), p->controlMode,
                 ControlModeName( p->controlMode ), p->errorCode );
        AppendNum( rows, p->batteryVoltage, 6 );
        Appendf( rows, ",%u,%s\n", p->motionMode, MotionModeName( p->motionMode ) );
    }
    else if ( auto *p = dynamic_cast<RangerMotionStateDescriptor_t *>( &desc ) )
    {
        kind = "motion_state";
        header = "seq,timestamp_ns,motion_mode,motion_mode_name\n";
        Appendf( rows, "%llu,%llu,%u,%s\n", n, (unsigned long long) p->timestampNs, p->motionMode,
                 MotionModeName( p->motionMode ) );
    }
    else if ( auto *p = dynamic_cast<RangerActuatorStateArrayDescriptor_t *>( &desc ) )
    {
        kind = "actuator_state";
        header = "seq,timestamp_ns,id,driver_voltage_v,driver_temp_c,motor_temp_c,driver_state,"
                 "rpm,current_a,pulse_count,motor_angle_rad,motor_speed_mps\n";
        const uint32_t count = std::min<uint32_t>( p->stateCount, p->states.size() );
        for ( uint32_t i = 0; i < count; i++ )
        {
            const RangerActuatorState_t &a = p->states[i];
            Appendf( rows, "%llu,%llu,%u,", n, (unsigned long long) p->timestampNs, a.id );
            AppendNum( rows, a.driver.driverVoltage, 6 );
            rows += ',';
            AppendNum( rows, a.driver.driverTemperature, 6 );
            rows += ',';
            AppendNum( rows, a.driver.motorTemperature, 6 );
            Appendf( rows, ",%u,%d,", a.driver.driverState, a.motor.rpm );
            AppendNum( rows, a.motor.current, 6 );
            Appendf( rows, ",%d,", a.motor.pulseCount );
            // The steering angle and the wheel speed are only given for the first four actuators.
            if ( i < 4 )
            {
                AppendNum( rows, a.motor.motorAngles, 6 );
                rows += ',';
                AppendNum( rows, a.motor.motorSpeeds, 6 );
            }
            else
            {
                rows += ',';
            }
            rows += '\n';
        }
    }
    else
    {
        kind = "unknown";
        return false;
    }
    return true;
}

class SampleMsgRecorder : public SampleIF
{
public:
    SampleMsgRecorder() = default;
    ~SampleMsgRecorder() = default;

    QCStatus_e Init( std::string name, SampleConfig_t &config ) override;
    QCStatus_e Start() override;
    QCStatus_e Stop() override;
    QCStatus_e Deinit() override;

private:
    /** @brief One recorded topic. */
    struct Topic_t
    {
        std::string name;
        DataSubscriber<RobotBaseFrameRef_t> sub;
        uint64_t received = 0;   // seen, including the ones dropped for the rate
        uint64_t shown = 0;      // echoed
        uint64_t dumped = 0;
        bool bFileFailed = false;   // the CSV could not be created: do not try again
        FILE *file = nullptr;       // the CSV of the topic, created with its first dumped message
        std::string kind;           // the descriptor type the CSV header is of
        bool bSkipWarned = false;
        std::chrono::steady_clock::time_point lastShown;
    };

    bool Due( Topic_t &topic, std::chrono::steady_clock::time_point now ) const;
    void Dump( Topic_t &topic, Memory::QCBufferDescriptorBase_t &desc );
    void Handle( Topic_t &topic, RobotBaseFrameRef_t &frame );
    void ThreadMain();

private:
    std::vector<std::unique_ptr<Topic_t>> m_topics;
    std::thread m_thread;
    std::atomic<bool> m_stop{ false };

    bool m_bEcho = true;
    bool m_bDump = false;
    uint32_t m_rate = 1;
};

QCStatus_e SampleMsgRecorder::Init( std::string name, SampleConfig_t &config )
{
    QCStatus_e ret = SampleIF::Init( name );

    if ( QC_STATUS_OK == ret )
    {
        std::string mode = Get( config, "mode", "echo" );
        m_bEcho = ( "echo" == mode ) || ( "both" == mode );
        m_bDump = ( "dump" == mode ) || ( "both" == mode );
        m_rate = Get( config, "rate", (uint32_t) 1 );
        if ( !m_bEcho && !m_bDump )
        {
            QC_ERROR( "mode must be echo, dump or both, not %s", mode.c_str() );
            ret = QC_STATUS_BAD_ARGUMENTS;
        }
    }

    if ( QC_STATUS_OK == ret )
    {
        std::stringstream list( Get( config, "topic", "" ) );
        std::string item;
        while ( std::getline( list, item, ',' ) )
        {
            if ( item.empty() )
            {
                continue;
            }
            auto topic = std::make_unique<Topic_t>();
            topic->name = item;
            // FIFO: a message is not dropped for a newer one before it was looked at.
            // Subscriber names must be unique on a topic.
            ret = topic->sub.Init( name, item, 8, false );
            if ( QC_STATUS_OK != ret )
            {
                QC_ERROR( "cannot subscribe to %s: %d", item.c_str(), ret );
                break;
            }
            m_topics.push_back( std::move( topic ) );
        }
        if ( ( QC_STATUS_OK == ret ) && m_topics.empty() )
        {
            QC_ERROR( "topic is required, e.g. -k topic -v /base/odom" );
            ret = QC_STATUS_BAD_ARGUMENTS;
        }
    }

    if ( ( QC_STATUS_OK == ret ) && m_bDump )
    {
        QC_INFO( "dump to /tmp/%s_<topic>.csv", name.c_str() );
    }

    return ret;
}

bool SampleMsgRecorder::Due( Topic_t &topic, std::chrono::steady_clock::time_point now ) const
{
    if ( ( 0 == m_rate ) || ( 0 == topic.shown ) )
    {
        return true;
    }
    return ( now - topic.lastShown ) >= std::chrono::nanoseconds( 1000000000ULL / m_rate );
}

void SampleMsgRecorder::Handle( Topic_t &topic, RobotBaseFrameRef_t &frame )
{
    topic.received++;

    // Dump every message, echo only the ones the rate lets through.
    if ( m_bDump )
    {
        Dump( topic, frame->Descriptor() );
    }

    auto now = std::chrono::steady_clock::now();
    if ( m_bEcho && Due( topic, now ) )
    {
        std::string kind;
        std::string body = FormatRobotBaseDescriptor( frame->Descriptor(), kind );
        topic.lastShown = now;
        topic.shown++;
        // One log call per message: the logger adds the line break, and logs per call.
        QC_INFO( "--- %s  %s  seq %llu\n%s", topic.name.c_str(), kind.c_str(),
                 (unsigned long long) topic.received, body.c_str() );
    }
}

/** Append the rows of one message to the CSV of its topic, creating the file with its header. */
void SampleMsgRecorder::Dump( Topic_t &topic, Memory::QCBufferDescriptorBase_t &desc )
{
    if ( topic.bFileFailed )
    {
        return;
    }
    std::string kind, header, rows;
    if ( !FormatRobotBaseCsv( desc, topic.received, kind, header, rows ) )
    {
        if ( !topic.bSkipWarned )
        {
            topic.bSkipWarned = true;
            QC_WARN( "%s: a descriptor with no CSV format (%s), not dumped", topic.name.c_str(),
                     desc.name.CStr() );
        }
        return;
    }

    if ( nullptr == topic.file )
    {
        // /base/odom -> /tmp/<name>_base_odom.csv
        std::string tag;
        for ( char c : topic.name )
        {
            tag += ( std::isalnum( static_cast<unsigned char>( c ) ) || ( '-' == c ) ) ? c : '_';
        }
        tag.erase( 0, tag.find_first_not_of( '_' ) );
        std::string path = "/tmp/" + m_name + "_" + tag + ".csv";
        topic.file = fopen( path.c_str(), "w" );
        if ( nullptr == topic.file )
        {
            QC_ERROR( "cannot create %s", path.c_str() );
            topic.bFileFailed = true;   // do not try again for every message
            return;
        }
        QC_INFO( "%s: dump to %s", topic.name.c_str(), path.c_str() );
        fputs( header.c_str(), topic.file );
        topic.kind = kind;
    }
    else if ( kind != topic.kind )
    {
        // One CSV has one header: a topic that changes its descriptor type is not mixed in.
        if ( !topic.bSkipWarned )
        {
            topic.bSkipWarned = true;
            QC_WARN( "%s: %s after %s, not dumped", topic.name.c_str(), kind.c_str(),
                     topic.kind.c_str() );
        }
        return;
    }

    fputs( rows.c_str(), topic.file );
    fflush( topic.file );   // so that the file can be read while recording
    topic.dumped++;
}

void SampleMsgRecorder::ThreadMain()
{
    while ( false == m_stop )
    {
        bool any = false;
        for ( std::unique_ptr<Topic_t> &topic : m_topics )
        {
            RobotBaseFrameRef_t frame;
            // Wait on none: one thread serves every topic.
            if ( QC_STATUS_OK == topic->sub.Receive( frame, 0 ) )
            {
                any = true;
                if ( nullptr != frame )
                {
                    Handle( *topic, frame );
                }
            }
        }
        if ( !any )
        {
            std::this_thread::sleep_for( std::chrono::milliseconds( 5 ) );
        }
    }
}

QCStatus_e SampleMsgRecorder::Start()
{
    m_stop = false;
    m_thread = std::thread( &SampleMsgRecorder::ThreadMain, this );
    return QC_STATUS_OK;
}

QCStatus_e SampleMsgRecorder::Stop()
{
    m_stop = true;
    if ( m_thread.joinable() )
    {
        m_thread.join();
    }
    for ( std::unique_ptr<Topic_t> &topic : m_topics )
    {
        QC_INFO( "%s: %llu received, %llu echoed, %llu dumped", topic->name.c_str(),
                 (unsigned long long) topic->received, (unsigned long long) topic->shown,
                 (unsigned long long) topic->dumped );
    }
    for ( std::unique_ptr<Topic_t> &topic : m_topics )
    {
        if ( nullptr != topic->file )
        {
            fclose( topic->file );
            topic->file = nullptr;
        }
    }
    return QC_STATUS_OK;
}

QCStatus_e SampleMsgRecorder::Deinit()
{
    m_topics.clear();
    return QC_STATUS_OK;
}

REGISTER_SAMPLE( MsgRecorder, SampleMsgRecorder );

}   // namespace sample
}   // namespace QC
