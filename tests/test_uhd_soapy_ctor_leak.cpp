// Copyright (c) 2026 SoapyUHD contributors
// SPDX-License-Identifier: GPL-3.0
//
// The Soapy device must be released when the UHDSoapyDevice constructor throws.

#include "UHDSoapyDevice.cpp"
#include "FakeSoapyDevice.hpp"

static void test_device_released_when_constructor_throws()
{
    uhd::device_addr_t args = fakeDeviceArgs();
    args["rx_map"] = "bad";

    bool threw = false;
    try
    {
        makeUHDSoapyDevice(args);
    }
    catch (const std::runtime_error &)
    {
        threw = true;
    }
    CHECK(threw);
    CHECK(fakeSoapyState().liveDevices == 0);
}

int main()
{
    test_device_released_when_constructor_throws();
    return finishTests();
}
