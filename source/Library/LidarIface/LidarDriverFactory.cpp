// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "ILidarDriver.hpp"

namespace QC
{
namespace Library
{

// One entry per driver. Each is compiled only when its vendor SDK was found,
// see CMakeLists.txt; the node reports QC_STATUS_UNSUPPORTED otherwise.
#ifdef QRB_LIDAR_DRIVER_LIVOX
std::unique_ptr<ILidarDriver> CreateLivoxDriver();
#endif

std::unique_ptr<ILidarDriver> CreateLidarDriver( const std::string &driver )
{
    std::unique_ptr<ILidarDriver> pDriver;

#ifdef QRB_LIDAR_DRIVER_LIVOX
    if ( "livox" == driver )
    {
        pDriver = CreateLivoxDriver();
    }
#endif
    (void) driver;

    return pDriver;
}

}   // namespace Library
}   // namespace QC
