// Copyright (c) 2026 SoapyUHD contributors
// SPDX-License-Identifier: GPL-3.0
//
// The device-level recv_async_msg() must find a TX streamer on any channel.

#include "UHDSoapyDevice.cpp"
#include "FakeSoapyDevice.hpp"

static void test_device_async_msg_uses_streamer_on_channel_1()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    uhd::stream_args_t args("fc32");
    args.channels.push_back(1);
    uhd::tx_streamer::sptr tx = dev->get_tx_stream(args);
    fakeSoapyState().statusRet = 0;
    fakeSoapyState().statusFlags = SOAPY_SDR_END_BURST;

    uhd::async_metadata_t md;
    CHECK(dev->recv_async_msg(md, 0.05));
    CHECK(md.event_code == uhd::async_metadata_t::EVENT_CODE_BURST_ACK);
}

static void test_device_async_msg_without_tx_streamer_returns_false()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    fakeSoapyState().statusRet = 0;

    uhd::async_metadata_t md;
    CHECK(not dev->recv_async_msg(md, 0.05));
}

static void test_device_async_msg_skips_released_streamer()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    uhd::stream_args_t args0("fc32");
    args0.channels.push_back(0);
    uhd::tx_streamer::sptr released = dev->get_tx_stream(args0);
    uhd::stream_args_t args1("fc32");
    args1.channels.push_back(1);
    uhd::tx_streamer::sptr live = dev->get_tx_stream(args1);
    released.reset();
    fakeSoapyState().statusRet = 0;
    fakeSoapyState().statusFlags = SOAPY_SDR_END_BURST;

    uhd::async_metadata_t md;
    CHECK(dev->recv_async_msg(md, 0.05));
}

int main()
{
    test_device_async_msg_uses_streamer_on_channel_1();
    test_device_async_msg_without_tx_streamer_returns_false();
    test_device_async_msg_skips_released_streamer();
    return finishTests();
}
