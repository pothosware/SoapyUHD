// Copyright (c) 2026 SoapyUHD contributors
// SPDX-License-Identifier: GPL-3.0
//
// Smoke test for the UHD-side module (UHDSoapyDevice.cpp) against the fake Soapy driver.
// The module source is compiled into this executable so the test exercises the code in
// this tree, not a copy installed in UHD's module directory.

#include "UHDSoapyDevice.cpp"
#include "FakeSoapyDevice.hpp"

#include <complex>

static void test_device_make_and_unmake()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    CHECK(fakeSoapyState().liveDevices == 1);
    CHECK(dev->get_tree()->access<std::string>("/name").get() == FAKE_DRIVER_NAME);

    dev.reset();
    CHECK(fakeSoapyState().liveDevices == 0);
}

static void test_rx_stream_recv()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    {
        uhd::rx_streamer::sptr rx = dev->get_rx_stream(uhd::stream_args_t("fc32"));
        CHECK(fakeSoapyState().liveStreams == 1);

        std::vector<std::complex<float>> buff(100);
        uhd::rx_metadata_t md;
        const size_t n = rx->recv(&buff.front(), buff.size(), md, 0.1);
        CHECK(n == buff.size());
        CHECK(md.error_code == uhd::rx_metadata_t::ERROR_CODE_NONE);
    }
    CHECK(fakeSoapyState().liveStreams == 0);
}

int main()
{
    test_device_make_and_unmake();
    test_rx_stream_recv();
    return finishTests();
}
