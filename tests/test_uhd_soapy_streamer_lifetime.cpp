// Copyright (c) 2026 SoapyUHD contributors
// SPDX-License-Identifier: GPL-3.0
//
// Streamers must stay usable after the application releases the device handle.

#include "UHDSoapyDevice.cpp"
#include "FakeSoapyDevice.hpp"

#include <complex>

static void test_rx_streamer_outlives_device()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    dev->get_tree()->access<double>("/mboards/0/rx_dsps/0/rate/value").set(1e6);
    uhd::rx_streamer::sptr rx = dev->get_rx_stream(uhd::stream_args_t("fc32"));

    dev.reset();
    CHECK(fakeSoapyState().liveDevices == 1);

    std::vector<std::complex<float>> buff(100);
    uhd::rx_metadata_t md;
    CHECK(rx->recv(&buff.front(), buff.size(), md, 0.1) == buff.size());

    rx.reset();
    CHECK(fakeSoapyState().liveStreams == 0);
    CHECK(fakeSoapyState().liveDevices == 0);
}

static void test_tx_streamer_outlives_device()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    uhd::tx_streamer::sptr tx = dev->get_tx_stream(uhd::stream_args_t("fc32"));

    dev.reset();
    CHECK(fakeSoapyState().liveDevices == 1);

    std::vector<std::complex<float>> buff(100);
    uhd::tx_metadata_t md;
    CHECK(tx->send(&buff.front(), buff.size(), md, 0.1) == buff.size());

    tx.reset();
    CHECK(fakeSoapyState().liveStreams == 0);
    CHECK(fakeSoapyState().liveDevices == 0);
}

int main()
{
    test_rx_streamer_outlives_device();
    test_tx_streamer_outlives_device();
    return finishTests();
}
