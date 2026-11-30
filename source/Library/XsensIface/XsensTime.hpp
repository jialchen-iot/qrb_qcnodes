// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

/**
 * @file XsensTime.hpp
 * @brief The time of an Xsens MTi sample: what the wrapper of XDA needs to turn the time items of a
 * packet into values the IMU node can stamp with. No XDA type is used, so that the unit tests of
 * the node cover them.
 */

#ifndef QC_LIBS_XSENS_TIME_HPP
#define QC_LIBS_XSENS_TIME_HPP

#include <time.h>

#include <cstdint>
#include <cstdlib>

namespace QC
{
namespace libs
{
namespace XsensIface
{

/** @brief The sample time of the sensor counts in ticks of 100 us. */
constexpr int64_t kNsPerSampleTimeTick = 100000;

/** @brief UTC validity bits of the sensor: the date, the time of day, and the time of day with no
 * uncertainty of seconds left. A UTC time is used only if all three are set. */
constexpr uint8_t kUtcValidMask = 0x7u;

/**
 * @brief Unwraps the 32-bit SampleTimeFine counter of the sensor into a 64-bit tick count that
 * does not wrap.
 *
 * The counter wraps after one day (864000000 ticks, as XDA's packet stamper takes it), though the
 * ROS driver takes 2^32 ticks. Both are handled: the step between two values is read as the one of
 * the possible steps, with a wrap at either of the two, that is the smallest. The step between two
 * consecutive packets is far smaller than half a day, so this is unambiguous, also for a packet
 * that arrives late (a negative step).
 *
 * The first value is the start of the count: only the differences between the results are
 * meaningful.
 */
class SampleTimeUnwrapper
{
public:
    /** @brief Forgets the previous value: the next one starts a new count. */
    void Reset() { m_bHaveValue = false; }

    /**
     * @brief Takes the next raw value of the counter.
     * @return The tick count, as a 64-bit value which is not wrapped.
     */
    uint64_t Unwrap( uint32_t raw )
    {
        if ( false == m_bHaveValue )
        {
            m_bHaveValue = true;
            m_count = static_cast<int64_t>( raw );
        }
        else
        {
            m_count += Step( static_cast<int64_t>( raw ) - static_cast<int64_t>( m_previous ) );
        }
        m_previous = raw;

        return static_cast<uint64_t>( m_count );
    }

private:
    static constexpr int64_t kDayTicks = 864000000;
    static constexpr int64_t kCounter32Ticks = 4294967296LL;

    /** @brief The step the difference of two raw values stands for. */
    static int64_t Step( int64_t difference )
    {
        int64_t best = difference;

        for ( const int64_t modulus : { kDayTicks, kCounter32Ticks } )
        {
            for ( const int64_t candidate : { difference - modulus, difference + modulus } )
            {
                if ( std::llabs( candidate ) < std::llabs( best ) )
                {
                    best = candidate;
                }
            }
        }

        return best;
    }

    bool m_bHaveValue = false;
    uint32_t m_previous = 0;
    int64_t m_count = 0;
};

/**
 * @brief The UTC time of the sensor as nanoseconds since the Unix epoch.
 * @param[in] valid The validity bits of the sensor, all of kUtcValidMask must be set.
 * @param[out] ns The time, set if the function returns true.
 * @return false if the sensor does not report a valid UTC time, or the time makes no sense.
 */
inline bool UtcToNs( uint16_t year, uint8_t month, uint8_t day, uint8_t hour, uint8_t minute,
                     uint8_t second, uint32_t nano, uint8_t valid, uint64_t &ns )
{
    bool bValid = ( kUtcValidMask == ( valid & kUtcValidMask ) ) && ( nano < 1000000000u ) &&
                  ( month >= 1u ) && ( month <= 12u ) && ( day >= 1u ) && ( day <= 31u ) &&
                  ( hour <= 23u ) && ( minute <= 59u ) && ( second <= 60u );

    if ( bValid )
    {
        struct tm broken = {};
        broken.tm_year = static_cast<int>( year ) - 1900;
        broken.tm_mon = static_cast<int>( month ) - 1;
        broken.tm_mday = static_cast<int>( day );
        broken.tm_hour = static_cast<int>( hour );
        broken.tm_min = static_cast<int>( minute );
        broken.tm_sec = static_cast<int>( second );
        const time_t seconds = timegm( &broken );

        if ( seconds >= 0 )
        {
            ns = static_cast<uint64_t>( seconds ) * 1000000000ULL + nano;
        }
        else
        {
            bValid = false;
        }
    }

    return bValid;
}

}   // namespace XsensIface
}   // namespace libs
}   // namespace QC

#endif   // QC_LIBS_XSENS_TIME_HPP
