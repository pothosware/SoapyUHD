// Copyright (c) 2026 SoapyUHD contributors
// SPDX-License-Identifier: GPL-3.0
//
// recv_async_msg() must honor its timeout when the driver has no stream status,
// and must set the event code for every status it reports.

#include "UHDSoapyDevice.cpp"
#include "FakeSoapyDevice.hpp"

#include <chrono>

static uhd::tx_streamer::sptr makeTxStream(uhd::device::sptr dev)
{
    uhd::tx_streamer::sptr tx = dev->get_tx_stream(uhd::stream_args_t("fc32"));
    fakeSoapyState().resetCounters();
    return tx;
}

static void test_not_supported_waits_for_timeout_and_returns_false()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    uhd::tx_streamer::sptr tx = makeTxStream(dev);

    const double timeout = 0.05;
    const auto start = std::chrono::steady_clock::now();
    uhd::async_metadata_t md;
    CHECK(not tx->recv_async_msg(md, timeout));
    CHECK(not tx->recv_async_msg(md, timeout));
    const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - start;
    CHECK(elapsed.count() >= 2 * timeout * 0.9);
}

static void test_status_without_flags_does_not_keep_stale_event_code()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    uhd::tx_streamer::sptr tx = makeTxStream(dev);
    fakeSoapyState().statusRet = 0;

    uhd::async_metadata_t md;
    md.event_code = uhd::async_metadata_t::EVENT_CODE_UNDERFLOW;
    CHECK(tx->recv_async_msg(md, 0.05));
    CHECK(md.event_code != uhd::async_metadata_t::EVENT_CODE_UNDERFLOW);
}

static void test_end_burst_flag_is_burst_ack()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    uhd::tx_streamer::sptr tx = makeTxStream(dev);
    fakeSoapyState().statusRet = 0;
    fakeSoapyState().statusFlags = SOAPY_SDR_END_BURST;

    uhd::async_metadata_t md;
    CHECK(tx->recv_async_msg(md, 0.05));
    CHECK(md.event_code == uhd::async_metadata_t::EVENT_CODE_BURST_ACK);
}

static void test_corruption_is_seq_error()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    uhd::tx_streamer::sptr tx = makeTxStream(dev);
    fakeSoapyState().statusRet = SOAPY_SDR_CORRUPTION;

    uhd::async_metadata_t md;
    md.event_code = uhd::async_metadata_t::EVENT_CODE_BURST_ACK;
    CHECK(tx->recv_async_msg(md, 0.05));
    CHECK(md.event_code == uhd::async_metadata_t::EVENT_CODE_SEQ_ERROR);
}

static void test_underflow_is_underflow()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    uhd::tx_streamer::sptr tx = makeTxStream(dev);
    fakeSoapyState().statusRet = SOAPY_SDR_UNDERFLOW;

    uhd::async_metadata_t md;
    CHECK(tx->recv_async_msg(md, 0.05));
    CHECK(md.event_code == uhd::async_metadata_t::EVENT_CODE_UNDERFLOW);
}

int main()
{
    test_not_supported_waits_for_timeout_and_returns_false();
    test_status_without_flags_does_not_keep_stale_event_code();
    test_end_burst_flag_is_burst_ack();
    test_corruption_is_seq_error();
    test_underflow_is_underflow();
    return finishTests();
}
