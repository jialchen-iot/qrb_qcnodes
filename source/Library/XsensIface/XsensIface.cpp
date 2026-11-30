// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "XsensIface.hpp"

#include <mutex>
#include <utility>

namespace QC
{
namespace libs
{
namespace XsensIface
{

namespace
{

std::mutex g_factoryLock;
DeviceFactory_t g_factory;

}   // namespace

void SetDeviceFactory( DeviceFactory_t factory )
{
    std::lock_guard<std::mutex> lock( g_factoryLock );
    g_factory = std::move( factory );
}

std::unique_ptr<XsensDevice> CreateXsensDevice()
{
    DeviceFactory_t factory;

    {
        std::lock_guard<std::mutex> lock( g_factoryLock );
        factory = g_factory;
    }

    return ( nullptr != factory ) ? factory() : CreateXdaDevice();
}

}   // namespace XsensIface
}   // namespace libs
}   // namespace QC
