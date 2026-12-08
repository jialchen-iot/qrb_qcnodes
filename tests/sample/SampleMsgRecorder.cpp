// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file SampleMsgRecorder.cpp
 * @brief Echo, dump and check the messages of the samples, runnable with QCNodeSampleApp
 *        (-t MsgRecorder).
 *
 * It subscribes to every topic with the two message types of the samples, and records the one
 * that is published:
 *   - RobotBaseFrameRef_t, of SampleRobotBase (its outputs) and SampleRobotBaseControl (cmd_vel);
 *   - DescriptorRef_t, of SampleLidar (lidar_topic, imu_topic), SampleImu and SampleRealSense.
 * A DataBroker topic is typed: a topic of another message type (DataFrames_t, ...) is a different
 * topic even under the same name, and is not seen.
 *
 * Each message is written as text, one block per message, in the style of `ros2 topic echo`:
 *
 *   --- /base/battery_state  battery_state  seq 12
 *   timestamp_ns: 1764571234567890123
 *   frame_id: base_link
 *   voltage: 48.10
 *   ...
 *
 * Known descriptors, by their dynamic type: TwistDescriptor_t, OdometryDescriptor_t,
 * BatteryStateDescriptor_t, TFMessageDescriptor_t, the three of QRB::Memory::Vendor::Agilex
 * (RangerSystemStateDescriptor_t, RangerMotionStateDescriptor_t,
 * RangerActuatorStateArrayDescriptor_t), CustomMsgDescriptor_t of QRB::Memory::Vendor::Livox
 * (Lidar point_format livox_custom), PointCloudDescriptor_t (Lidar point_format livox, RealSense)
 * and ImuDescriptor_t. Any other descriptor is shown with its name and size, and counted.
 *
 * Each message is checked, as `ros2 topic hz` would: the timestamps of a topic must not go back,
 * and the size of a point cloud must match its point count. At Stop() one line per topic gives
 * the count, the receive rate, the timestamp period (min / avg / max), the points per frame or
 * the mean |acc| of an IMU, the timestamps that went back and the inconsistent frames. Stop()
 * fails when a frame was inconsistent.
 *
 * The message is let go once it is formatted, so that it does not keep a buffer of the node that
 * published it, or hold_ms later to act as a slow subscriber: once the held messages take every
 * buffer of the node (buffer_count of the Lidar node), the node drops frames. Echo is limited by
 * rate, the extra messages are dropped, not queued; dump is not limited, it writes every message.
 * A topic queue keeps up to queue_depth messages and drops the oldest beyond.
 *
 * Dump writes one CSV file per topic, /tmp/<name>_<topic>.csv with the "/" of the topic as "_",
 * e.g. /tmp/rec_base_odom.csv or /tmp/rec_livox_lidar.csv, for a spreadsheet or pandas. The
 * columns depend on the descriptor type and the header is written with the first message. One row
 * per message, except where a message holds several elements: tf has one row per transform,
 * actuator_state one per actuator; the seq column tells which message a row belongs to. A point
 * cloud row holds its header and first point; with points_every N, every point of one frame in N
 * is written too, to /tmp/<name>_<topic>_points.csv (0, the default, writes none: a MID-360 gives
 * about 200000 points per second). A value that is not given (NaN, the steering angle and wheel
 * speed of actuators 4 to 7) is empty. A descriptor this sample does not know is not dumped.
 *
 * Attributes:
 *   topic        : (required) the topics to record, comma separated, e.g.
 *                  /base/odom,/base/battery_state or /livox/lidar,/livox/imu
 *   mode         : (optional) echo (log each message, default), dump (write the CSV files), or
 *                  both
 *   rate         : (optional) echo at most that many messages per second and topic, 0 for all,
 *                  default 1. It does not limit dump, which writes every message.
 *   points_every : (optional) with dump, write every point of one frame in N, default 0 (none)
 *   hold_ms      : (optional) keep each message that long before letting it go, default 0
 *   queue_depth  : (optional) messages queued per topic, default 8
 */

#include "QC/sample/DataBroker.hpp"
#include "QC/sample/SampleIF.hpp"
#include "QRB/Memory/Geometry/TFMessageDescriptor.hpp"
#include "QRB/Memory/Geometry/TwistDescriptor.hpp"
#include "QRB/Memory/Navigation/OdometryDescriptor.hpp"
#include "QRB/Memory/Sensor/BatteryStateDescriptor.hpp"
#include "QRB/Memory/Sensor/ImuDescriptor.hpp"
#include "QRB/Memory/Sensor/PointCloudDescriptor.hpp"
#include "QRB/Memory/Vendor/Agilex/ActuatorStateArrayDescriptor.hpp"
#include "QRB/Memory/Vendor/Agilex/MotionStateDescriptor.hpp"
#include "QRB/Memory/Vendor/Agilex/SystemStateDescriptor.hpp"
#include "QRB/Memory/Vendor/Livox/CustomMsgDescriptor.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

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

/**
 * @brief The message type of the Lidar, Imu and RealSense samples on the DataBroker topics. The
 *        same as in SampleLidar.cpp: the topics are typed, so keep the definitions identical.
 */
typedef std::shared_ptr<Memory::QCBufferDescriptorBase_t> DescriptorRef_t;

namespace
{

using namespace QRB::Memory;
using namespace QRB::Memory::Vendor::Agilex;
using QRB::Memory::Vendor::Livox::CustomMsgDescriptor_t;
using QRB::Memory::Vendor::Livox::CustomPoint_t;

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

/** @brief Point @p index of a CustomMsg, copied: the buffer may be unaligned. */
CustomPoint_t CustomPointAt( const CustomMsgDescriptor_t &msg, uint32_t index )
{
    CustomPoint_t point{};
    if ( index < msg.pointNum )
    {
        std::memcpy( &point,
                     static_cast<const uint8_t *>( msg.GetDataPtr() ) + index * sizeof( point ),
                     sizeof( point ) );
    }
    return point;
}

/** @brief The byte offset of the "x" field of a PointCloud2; x, y, z are consecutive float32. */
uint32_t XOffset( const PointCloudDescriptor_t &cloud )
{
    for ( uint32_t i = 0; i < cloud.numFields; i++ )
    {
        if ( 0 == std::strcmp( "x", cloud.fields[i].name.CStr() ) )
        {
            return cloud.fields[i].offset;
        }
    }
    return 0U;
}

/** @brief x, y, z of point @p index of a PointCloud2, copied: the buffer may be unaligned. */
void CloudPointAt( const PointCloudDescriptor_t &cloud, uint32_t xOffset, uint32_t index,
                   float xyz[3] )
{
    xyz[0] = xyz[1] = xyz[2] = 0.0f;
    if ( index < cloud.width )
    {
        std::memcpy( xyz,
                     static_cast<const uint8_t *>( cloud.GetDataPtr() ) +
                             static_cast<size_t>( index ) * cloud.pointStep + xOffset,
                     3U * sizeof( float ) );
    }
}

}   // namespace

/**
 * @brief The text of one descriptor, the YAML-like body of a message. Known descriptors are shown
 *        field by field, any other by its name, type and size.
 * @return the text, and in @p kind the short name of the descriptor type
 */
std::string FormatDescriptor( Memory::QCBufferDescriptorBase_t &desc, std::string &kind )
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
    else if ( auto *p = dynamic_cast<CustomMsgDescriptor_t *>( &desc ) )
    {
        kind = "custom_msg";
        CustomPoint_t first = CustomPointAt( *p, 0U );
        CustomPoint_t last = CustomPointAt( *p, ( 0U < p->pointNum ) ? p->pointNum - 1U : 0U );
        Appendf( out, "timestamp_ns: %llu\n", (unsigned long long) p->timestampNs );
        Appendf( out, "timebase_ns: %llu\n", (unsigned long long) p->timebase );
        Appendf( out, "frame_id: %s\n", p->frameId.CStr() );
        Appendf( out, "lidar_id: %u\n", static_cast<unsigned>( p->lidarId ) );
        Appendf( out, "point_num: %u\n", p->pointNum );
        Appendf( out,
                 "first: [%.3f, %.3f, %.3f] reflectivity %u tag 0x%02x line %u offset_time %u\n",
                 first.x, first.y, first.z, first.reflectivity, first.tag, first.line,
                 first.offsetTime );
        Appendf( out, "last offset_time: %u ns\n", last.offsetTime );
    }
    else if ( auto *p = dynamic_cast<PointCloudDescriptor_t *>( &desc ) )
    {
        kind = "point_cloud2";
        float first[3];
        CloudPointAt( *p, XOffset( *p ), 0U, first );
        Appendf( out, "timestamp_ns: %llu\n", (unsigned long long) p->timestampNs );
        Appendf( out, "frame_id: %s\n", p->frameId.CStr() );
        Appendf( out, "width: %u height: %u point_step: %u row_step: %u is_dense: %s\n", p->width,
                 p->height, p->pointStep, p->rowStep, p->isDense ? "true" : "false" );
        out += "fields:";
        for ( uint32_t i = 0; i < p->numFields; i++ )
        {
            Appendf( out, " %s@%u", p->fields[i].name.CStr(), p->fields[i].offset );
        }
        out += "\n";
        Appendf( out, "first: [%.3f, %.3f, %.3f]\n", first[0], first[1], first[2] );
    }
    else if ( auto *p = dynamic_cast<ImuDescriptor_t *>( &desc ) )
    {
        kind = "imu";
        Appendf( out, "timestamp_ns: %llu\n", (unsigned long long) p->timestampNs );
        Appendf( out, "frame_id: %s\n", p->frameId.CStr() );
        Appendf( out, "angular_velocity: [%.4f, %.4f, %.4f]\n", p->angular_velocity.x,
                 p->angular_velocity.y, p->angular_velocity.z );
        Appendf( out, "linear_acceleration: [%.4f, %.4f, %.4f]\n", p->linear_acceleration.x,
                 p->linear_acceleration.y, p->linear_acceleration.z );
        Appendf( out, "orientation: [%.4f, %.4f, %.4f, %.4f]\n", p->orientation.x,
                 p->orientation.y, p->orientation.z, p->orientation.w );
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
bool FormatDescriptorCsv( Memory::QCBufferDescriptorBase_t &desc, uint64_t seq, std::string &kind,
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
    else if ( auto *p = dynamic_cast<CustomMsgDescriptor_t *>( &desc ) )
    {
        kind = "custom_msg";
        header = "seq,timestamp_ns,timebase_ns,frame_id,lidar_id,point_num,valid_size,first_x,"
                 "first_y,first_z,first_reflectivity,last_offset_time_ns\n";
        CustomPoint_t first = CustomPointAt( *p, 0U );
        CustomPoint_t last = CustomPointAt( *p, ( 0U < p->pointNum ) ? p->pointNum - 1U : 0U );
        Appendf( rows, "%llu,%llu,%llu,", n, (unsigned long long) p->timestampNs,
                 (unsigned long long) p->timebase );
        AppendText( rows, p->frameId.CStr() );
        Appendf( rows, ",%u,%u,%zu,%.4f,%.4f,%.4f,%u,%u\n", static_cast<unsigned>( p->lidarId ),
                 p->pointNum, p->validSize, first.x, first.y, first.z, first.reflectivity,
                 last.offsetTime );
    }
    else if ( auto *p = dynamic_cast<PointCloudDescriptor_t *>( &desc ) )
    {
        kind = "point_cloud2";
        header = "seq,timestamp_ns,frame_id,width,height,point_step,row_step,is_dense,valid_size,"
                 "first_x,first_y,first_z\n";
        float first[3];
        CloudPointAt( *p, XOffset( *p ), 0U, first );
        Appendf( rows, "%llu,%llu,", n, (unsigned long long) p->timestampNs );
        AppendText( rows, p->frameId.CStr() );
        Appendf( rows, ",%u,%u,%u,%u,%d,%zu,%.4f,%.4f,%.4f\n", p->width, p->height, p->pointStep,
                 p->rowStep, p->isDense ? 1 : 0, p->validSize, first[0], first[1], first[2] );
    }
    else if ( auto *p = dynamic_cast<ImuDescriptor_t *>( &desc ) )
    {
        kind = "imu";
        header = "seq,timestamp_ns,frame_id,gyro_x,gyro_y,gyro_z,acc_x,acc_y,acc_z,orient_x,"
                 "orient_y,orient_z,orient_w\n";
        Appendf( rows, "%llu,%llu,", n, (unsigned long long) p->timestampNs );
        AppendText( rows, p->frameId.CStr() );
        Appendf( rows, ",%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                 p->angular_velocity.x, p->angular_velocity.y, p->angular_velocity.z,
                 p->linear_acceleration.x, p->linear_acceleration.y, p->linear_acceleration.z,
                 p->orientation.x, p->orientation.y, p->orientation.z, p->orientation.w );
    }
    else
    {
        kind = "unknown";
        return false;
    }
    return true;
}

/**
 * @brief The CSV of every point of a point cloud, each row ending with a line break.
 * @return false for a descriptor that is not a point cloud
 */
bool FormatPointsCsv( Memory::QCBufferDescriptorBase_t &desc, uint64_t seq, std::string &header,
                      std::string &rows )
{
    header.clear();
    rows.clear();
    const unsigned long long n = seq;

    if ( auto *p = dynamic_cast<CustomMsgDescriptor_t *>( &desc ) )
    {
        header = "seq,index,offset_time_ns,x,y,z,reflectivity,tag,line\n";
        rows.reserve( static_cast<size_t>( p->pointNum ) * 48U );
        for ( uint32_t i = 0; i < p->pointNum; i++ )
        {
            CustomPoint_t pt = CustomPointAt( *p, i );
            Appendf( rows, "%llu,%u,%u,%.4f,%.4f,%.4f,%u,%u,%u\n", n, i, pt.offsetTime, pt.x, pt.y,
                     pt.z, pt.reflectivity, pt.tag, pt.line );
        }
    }
    else if ( auto *p = dynamic_cast<PointCloudDescriptor_t *>( &desc ) )
    {
        header = "seq,index,x,y,z\n";
        const uint32_t xOffset = XOffset( *p );
        rows.reserve( static_cast<size_t>( p->width ) * 40U );
        for ( uint32_t i = 0; i < p->width; i++ )
        {
            float xyz[3];
            CloudPointAt( *p, xOffset, i, xyz );
            Appendf( rows, "%llu,%u,%.4f,%.4f,%.4f\n", n, i, xyz[0], xyz[1], xyz[2] );
        }
    }
    else
    {
        return false;
    }
    return true;
}

namespace
{

/** @brief What the checks of a message look at. */
struct Facts_t
{
    const char *kind = "unknown";   // the same short name as FormatDescriptor gives
    bool bKnown = true;
    bool bTimestamp = false;   // a message timestamp is given (not by tf, one per transform)
    uint64_t timestampNs = 0;
    bool bCloud = false;
    uint32_t points = 0;
    bool bConsistent = true;   // the size of a point cloud matches its point count
    bool bImu = false;
    double accNorm = 0.0;
};

Facts_t FactsOf( Memory::QCBufferDescriptorBase_t &desc )
{
    Facts_t f;
    auto stamp = [&f]( const char *kind, uint64_t ts ) {
        f.kind = kind;
        f.bTimestamp = true;
        f.timestampNs = ts;
    };

    if ( auto *p = dynamic_cast<TwistDescriptor_t *>( &desc ) )
    {
        stamp( "twist", p->timestampNs );
    }
    else if ( auto *p = dynamic_cast<OdometryDescriptor_t *>( &desc ) )
    {
        stamp( "odometry", p->timestampNs );
    }
    else if ( auto *p = dynamic_cast<BatteryStateDescriptor_t *>( &desc ) )
    {
        stamp( "battery_state", p->timestampNs );
    }
    else if ( nullptr != dynamic_cast<TFMessageDescriptor_t *>( &desc ) )
    {
        f.kind = "tf";
    }
    else if ( auto *p = dynamic_cast<RangerSystemStateDescriptor_t *>( &desc ) )
    {
        stamp( "system_state", p->timestampNs );
    }
    else if ( auto *p = dynamic_cast<RangerMotionStateDescriptor_t *>( &desc ) )
    {
        stamp( "motion_state", p->timestampNs );
    }
    else if ( auto *p = dynamic_cast<RangerActuatorStateArrayDescriptor_t *>( &desc ) )
    {
        stamp( "actuator_state", p->timestampNs );
    }
    else if ( auto *p = dynamic_cast<CustomMsgDescriptor_t *>( &desc ) )
    {
        stamp( "custom_msg", p->timestampNs );
        f.bCloud = true;
        f.points = p->pointNum;
        f.bConsistent = ( p->validSize == CustomMsgDescriptor_t::CalcBufferSize( p->pointNum ) );
    }
    else if ( auto *p = dynamic_cast<PointCloudDescriptor_t *>( &desc ) )
    {
        stamp( "point_cloud2", p->timestampNs );
        f.bCloud = true;
        f.points = p->width;
        f.bConsistent = ( p->rowStep == p->width * p->pointStep ) && ( p->validSize == p->rowStep );
    }
    else if ( auto *p = dynamic_cast<ImuDescriptor_t *>( &desc ) )
    {
        stamp( "imu", p->timestampNs );
        f.bImu = true;
        const auto &a = p->linear_acceleration;
        f.accNorm = std::sqrt( a.x * a.x + a.y * a.y + a.z * a.z );
    }
    else
    {
        f.bKnown = false;
    }
    return f;
}

/** @brief /base/odom -> base_odom */
std::string TopicTag( const std::string &topic )
{
    std::string tag;
    for ( char c : topic )
    {
        tag += ( std::isalnum( static_cast<unsigned char>( c ) ) || ( '-' == c ) ) ? c : '_';
    }
    tag.erase( 0, tag.find_first_not_of( '_' ) );
    return tag;
}

}   // namespace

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
    /** @brief One recorded topic, used by the recorder thread only until Stop(). */
    struct Topic_t
    {
        std::string name;
        // One topic name, two message types: the one that is published is recorded.
        DataSubscriber<RobotBaseFrameRef_t> baseSub;
        DataSubscriber<DescriptorRef_t> descSub;

        uint64_t received = 0;   // seen, including the ones dropped for the rate
        uint64_t shown = 0;      // echoed
        uint64_t dumped = 0;
        uint64_t unknown = 0;        // descriptors this sample does not know
        uint64_t inconsistent = 0;   // point clouds whose size and point count do not match
        uint64_t regressions = 0;    // timestamp before the one of the previous message
        std::string kind;            // the descriptor type of the first known message
        bool bKindWarned = false;
        bool bSkipWarned = false;

        bool bLastTs = false;
        uint64_t lastTs = 0;
        uint64_t periodCount = 0;
        double periodSumMs = 0.0;
        double periodMinMs = 0.0;
        double periodMaxMs = 0.0;

        uint64_t clouds = 0;   // point clouds, for the points statistics
        uint64_t pointsSum = 0;
        uint32_t pointsMin = 0;
        uint32_t pointsMax = 0;
        uint64_t imus = 0;
        double accNormSum = 0.0;

        std::chrono::steady_clock::time_point firstReceived;
        std::chrono::steady_clock::time_point lastReceived;
        std::chrono::steady_clock::time_point lastShown;

        FILE *file = nullptr;         // the CSV of the topic, created with its first message
        FILE *pointsFile = nullptr;   // the points CSV, with points_every
        bool bFileFailed = false;     // a CSV could not be created: do not try again
    };

    /** @brief A message kept for hold_ms. */
    struct Held_t
    {
        std::chrono::steady_clock::time_point until;
        std::shared_ptr<void> message;
    };

    bool Due( Topic_t &topic, std::chrono::steady_clock::time_point now ) const;
    void Check( Topic_t &topic, const Facts_t &facts );
    void Handle( Topic_t &topic, Memory::QCBufferDescriptorBase_t &desc,
                 std::shared_ptr<void> message );
    void Dump( Topic_t &topic, Memory::QCBufferDescriptorBase_t &desc );
    void DumpPoints( Topic_t &topic, Memory::QCBufferDescriptorBase_t &desc );
    FILE *Open( Topic_t &topic, const std::string &suffix, const std::string &header );
    void Report( const Topic_t &topic ) const;
    void ThreadMain();

private:
    std::vector<std::unique_ptr<Topic_t>> m_topics;
    std::deque<Held_t> m_held;
    std::thread m_thread;
    std::atomic<bool> m_stop{ false };

    bool m_bEcho = true;
    bool m_bDump = false;
    uint32_t m_rate = 1;
    uint32_t m_pointsEvery = 0;
    uint32_t m_holdMs = 0;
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
        m_pointsEvery = Get( config, "points_every", (uint32_t) 0 );
        m_holdMs = Get( config, "hold_ms", (uint32_t) 0 );
        if ( !m_bEcho && !m_bDump )
        {
            QC_ERROR( "mode must be echo, dump or both, not %s", mode.c_str() );
            ret = QC_STATUS_BAD_ARGUMENTS;
        }
    }

    if ( QC_STATUS_OK == ret )
    {
        uint32_t depth = Get( config, "queue_depth", (uint32_t) 8 );
        if ( 0U == depth )
        {
            depth = 1U;
        }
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
            // Subscriber names must be unique on a topic; the two types are two topics.
            ret = topic->baseSub.Init( name, item, depth, false );
            if ( QC_STATUS_OK == ret )
            {
                ret = topic->descSub.Init( name, item, depth, false );
            }
            if ( QC_STATUS_OK != ret )
            {
                QC_ERROR( "cannot subscribe to %s: %d", item.c_str(), ret );
                break;
            }
            m_topics.push_back( std::move( topic ) );
        }
        if ( ( QC_STATUS_OK == ret ) && m_topics.empty() )
        {
            QC_ERROR( "topic is required, e.g. -k topic -v /base/odom or /livox/lidar,/livox/imu" );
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

void SampleMsgRecorder::Check( Topic_t &topic, const Facts_t &facts )
{
    if ( !facts.bKnown )
    {
        topic.unknown++;
        return;
    }

    if ( topic.kind.empty() )
    {
        topic.kind = facts.kind;
    }
    else if ( ( facts.kind != topic.kind ) && !topic.bKindWarned )
    {
        // One CSV has one header: a topic that changes its descriptor type is not mixed in.
        topic.bKindWarned = true;
        QC_WARN( "%s: %s after %s, not dumped, the statistics mix them", topic.name.c_str(),
                 facts.kind, topic.kind.c_str() );
    }

    if ( !facts.bConsistent )
    {
        topic.inconsistent++;
    }

    if ( facts.bTimestamp )
    {
        if ( topic.bLastTs )
        {
            if ( facts.timestampNs < topic.lastTs )
            {
                topic.regressions++;
            }
            else
            {
                double periodMs = static_cast<double>( facts.timestampNs - topic.lastTs ) / 1e6;
                if ( 0U == topic.periodCount )
                {
                    topic.periodMinMs = periodMs;
                    topic.periodMaxMs = periodMs;
                }
                topic.periodMinMs = std::min( topic.periodMinMs, periodMs );
                topic.periodMaxMs = std::max( topic.periodMaxMs, periodMs );
                topic.periodSumMs += periodMs;
                topic.periodCount++;
            }
        }
        topic.bLastTs = true;
        topic.lastTs = facts.timestampNs;
    }

    if ( facts.bCloud )
    {
        topic.pointsMin =
                ( 0U == topic.clouds ) ? facts.points : std::min( topic.pointsMin, facts.points );
        topic.clouds++;
        topic.pointsMax = std::max( topic.pointsMax, facts.points );
        topic.pointsSum += facts.points;
    }
    if ( facts.bImu )
    {
        topic.imus++;
        topic.accNormSum += facts.accNorm;
    }
}

void SampleMsgRecorder::Handle( Topic_t &topic, Memory::QCBufferDescriptorBase_t &desc,
                                std::shared_ptr<void> message )
{
    auto now = std::chrono::steady_clock::now();
    topic.received++;
    if ( 1U == topic.received )
    {
        topic.firstReceived = now;
    }
    topic.lastReceived = now;

    Facts_t facts = FactsOf( desc );
    Check( topic, facts );

    // Dump every message, echo only the ones the rate lets through.
    if ( m_bDump )
    {
        Dump( topic, desc );
        if ( facts.bCloud && ( 0U != m_pointsEvery ) &&
             ( 0U == ( topic.received - 1U ) % m_pointsEvery ) )
        {
            DumpPoints( topic, desc );
        }
    }

    if ( m_bEcho && Due( topic, now ) )
    {
        std::string kind;
        std::string body = FormatDescriptor( desc, kind );
        topic.lastShown = now;
        topic.shown++;
        // One log call per message: the logger adds the line break, and logs per call.
        QC_INFO( "--- %s  %s  seq %llu\n%s", topic.name.c_str(), kind.c_str(),
                 (unsigned long long) topic.received, body.c_str() );
    }

    if ( 0U != m_holdMs )
    {
        // Keep the buffer of the publishing node, as a slow subscriber would.
        m_held.push_back( { now + std::chrono::milliseconds( m_holdMs ), std::move( message ) } );
    }
}

FILE *SampleMsgRecorder::Open( Topic_t &topic, const std::string &suffix,
                               const std::string &header )
{
    // /base/odom -> /tmp/<name>_base_odom.csv
    std::string path = "/tmp/" + m_name + "_" + TopicTag( topic.name ) + suffix + ".csv";
    FILE *file = fopen( path.c_str(), "w" );
    if ( nullptr == file )
    {
        QC_ERROR( "cannot create %s", path.c_str() );
        topic.bFileFailed = true;   // do not try again for every message
        return nullptr;
    }
    QC_INFO( "%s: dump to %s", topic.name.c_str(), path.c_str() );
    fputs( header.c_str(), file );
    return file;
}

/** Append the rows of one message to the CSV of its topic, creating the file with its header. */
void SampleMsgRecorder::Dump( Topic_t &topic, Memory::QCBufferDescriptorBase_t &desc )
{
    if ( topic.bFileFailed )
    {
        return;
    }
    std::string kind, header, rows;
    if ( !FormatDescriptorCsv( desc, topic.received, kind, header, rows ) )
    {
        if ( !topic.bSkipWarned )
        {
            topic.bSkipWarned = true;
            QC_WARN( "%s: a descriptor with no CSV format (%s), not dumped", topic.name.c_str(),
                     desc.name.CStr() );
        }
        return;
    }
    if ( kind != topic.kind )
    {
        return;   // a type after another, warned by Check()
    }

    if ( nullptr == topic.file )
    {
        topic.file = Open( topic, "", header );
        if ( nullptr == topic.file )
        {
            return;
        }
    }
    fputs( rows.c_str(), topic.file );
    fflush( topic.file );   // so that the file can be read while recording
    topic.dumped++;
}

/** Append every point of one frame to the points CSV of its topic. */
void SampleMsgRecorder::DumpPoints( Topic_t &topic, Memory::QCBufferDescriptorBase_t &desc )
{
    if ( topic.bFileFailed )
    {
        return;
    }
    std::string header, rows;
    if ( !FormatPointsCsv( desc, topic.received, header, rows ) )
    {
        return;
    }
    if ( nullptr == topic.pointsFile )
    {
        topic.pointsFile = Open( topic, "_points", header );
        if ( nullptr == topic.pointsFile )
        {
            return;
        }
    }
    fputs( rows.c_str(), topic.pointsFile );
    fflush( topic.pointsFile );
}

void SampleMsgRecorder::ThreadMain()
{
    while ( false == m_stop )
    {
        bool any = false;
        for ( std::unique_ptr<Topic_t> &topic : m_topics )
        {
            // Wait on none: one thread serves every topic.
            RobotBaseFrameRef_t frame;
            if ( QC_STATUS_OK == topic->baseSub.Receive( frame, 0 ) )
            {
                any = true;
                if ( nullptr != frame )
                {
                    Handle( *topic, frame->Descriptor(), frame );
                }
            }
            DescriptorRef_t descriptor;
            if ( QC_STATUS_OK == topic->descSub.Receive( descriptor, 0 ) )
            {
                any = true;
                if ( nullptr != descriptor )
                {
                    Handle( *topic, *descriptor, descriptor );
                }
            }
        }

        // Let go of the held messages that are due: the buffers go back to their node.
        auto now = std::chrono::steady_clock::now();
        while ( !m_held.empty() && ( m_held.front().until <= now ) )
        {
            m_held.pop_front();
        }

        if ( !any )
        {
            std::this_thread::sleep_for( std::chrono::milliseconds( 2 ) );
        }
    }
    m_held.clear();
}

void SampleMsgRecorder::Report( const Topic_t &topic ) const
{
    if ( 0U == topic.received )
    {
        QC_INFO( "%s %s: nothing received; is the topic published, with the same name?",
                 m_name.c_str(), topic.name.c_str() );
        return;
    }

    double seconds =
            std::chrono::duration<double>( topic.lastReceived - topic.firstReceived ).count();
    double rateHz = ( ( 1U < topic.received ) && ( 0.0 < seconds ) )
                            ? static_cast<double>( topic.received - 1U ) / seconds
                            : 0.0;

    std::string line;
    Appendf( line, "%s %s: %llu %s, rate %.2f Hz", m_name.c_str(), topic.name.c_str(),
             (unsigned long long) topic.received,
             topic.kind.empty() ? "messages" : topic.kind.c_str(), rateHz );
    if ( 0U < topic.periodCount )
    {
        Appendf( line, ", ts period min/avg/max %.2f/%.2f/%.2f ms", topic.periodMinMs,
                 topic.periodSumMs / static_cast<double>( topic.periodCount ), topic.periodMaxMs );
    }
    if ( 0U < topic.clouds )
    {
        Appendf( line, ", points min/avg/max %u/%.0f/%u", topic.pointsMin,
                 static_cast<double>( topic.pointsSum ) / static_cast<double>( topic.clouds ),
                 topic.pointsMax );
    }
    if ( 0U < topic.imus )
    {
        Appendf( line, ", mean |acc| %.4f", topic.accNormSum / static_cast<double>( topic.imus ) );
    }
    Appendf( line,
             "; %llu ts went back, %llu inconsistent, %llu unknown, %llu echoed, %llu dumped",
             (unsigned long long) topic.regressions, (unsigned long long) topic.inconsistent,
             (unsigned long long) topic.unknown, (unsigned long long) topic.shown,
             (unsigned long long) topic.dumped );
    QC_INFO( "%s", line.c_str() );
}

QCStatus_e SampleMsgRecorder::Start()
{
    m_stop = false;
    m_thread = std::thread( &SampleMsgRecorder::ThreadMain, this );
    return QC_STATUS_OK;
}

QCStatus_e SampleMsgRecorder::Stop()
{
    QCStatus_e ret = QC_STATUS_OK;

    m_stop = true;
    if ( m_thread.joinable() )
    {
        m_thread.join();
    }
    for ( std::unique_ptr<Topic_t> &topic : m_topics )
    {
        Report( *topic );
        if ( 0U != topic->inconsistent )
        {
            ret = QC_STATUS_FAIL;
        }
        if ( nullptr != topic->file )
        {
            fclose( topic->file );
            topic->file = nullptr;
        }
        if ( nullptr != topic->pointsFile )
        {
            fclose( topic->pointsFile );
            topic->pointsFile = nullptr;
        }
    }
    return ret;
}

QCStatus_e SampleMsgRecorder::Deinit()
{
    m_topics.clear();
    return QC_STATUS_OK;
}

REGISTER_SAMPLE( MsgRecorder, SampleMsgRecorder );

}   // namespace sample
}   // namespace QC
