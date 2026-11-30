// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "QC/Node/RobotBaseDriver.hpp"

#include <map>
#include <mutex>

namespace QC
{
namespace Node
{

namespace
{

// Function statics, so that a driver registering during static initialization finds the map
// constructed whatever the order of the translation units.
std::map<std::string, RobotBaseDriver_CreateFunction_t> &GetDriverMap()
{
    static std::map<std::string, RobotBaseDriver_CreateFunction_t> s_drivers;
    return s_drivers;
}

std::mutex &GetDriverMutex()
{
    static std::mutex s_mutex;
    return s_mutex;
}

}   // namespace

bool RegisterRobotBaseDriver( const std::string &type, RobotBaseDriver_CreateFunction_t createFnc )
{
    std::lock_guard<std::mutex> lock( GetDriverMutex() );
    return GetDriverMap().emplace( type, createFnc ).second;
}

std::unique_ptr<RobotBaseDriverIfs> CreateRobotBaseDriver( const std::string &type )
{
    std::lock_guard<std::mutex> lock( GetDriverMutex() );
    std::unique_ptr<RobotBaseDriverIfs> driver;
    auto it = GetDriverMap().find( type );
    if ( it != GetDriverMap().end() )
    {
        driver = it->second();
    }
    return driver;
}

std::vector<std::string> GetRobotBaseDriverTypes()
{
    std::lock_guard<std::mutex> lock( GetDriverMutex() );
    std::vector<std::string> types;
    for ( const auto &entry : GetDriverMap() )
    {
        types.push_back( entry.first );
    }
    return types;
}

}   // namespace Node
}   // namespace QC
