// Copyright (c) 2026 SoapyUHD contributors
// SPDX-License-Identifier: GPL-3.0
//
// End-of-burst metadata from UHD send() must reach the Soapy driver,
// including the common zero-length send used to terminate a burst.

#include "UHDSoapyDevice.cpp"
#include "FakeSoapyDevice.hpp"

#include <complex>

static void test_zero_length_end_of_burst_is_forwarded()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    uhd::tx_streamer::sptr tx = dev->get_tx_stream(uhd::stream_args_t("fc32"));
    fakeSoapyState().resetCounters();

    std::vector<std::complex<float>> buff(100);
    uhd::tx_metadata_t md;
    CHECK(tx->send(&buff.front(), buff.size(), md, 0.1) == buff.size());

    md.end_of_burst = true;
    CHECK(tx->send(&buff.front(), 0, md, 0.1) == 0);

    const std::vector<FakeWriteCall> &writes = fakeSoapyState().writeCalls;
    CHECK(writes.size() == 2);
    if (writes.size() == 2)
    {
        CHECK(writes[1].numElems == 0);
        CHECK((writes[1].flags & SOAPY_SDR_END_BURST) != 0);
    }
    CHECK(fakeSoapyState().deactivateCalls == 1);
}

static void test_zero_length_timed_end_of_burst_carries_time()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    uhd::tx_streamer::sptr tx = dev->get_tx_stream(uhd::stream_args_t("fc32"));
    fakeSoapyState().resetCounters();

    uhd::tx_metadata_t md;
    md.end_of_burst = true;
    md.has_time_spec = true;
    md.time_spec = uhd::time_spec_t(1.5);
    CHECK(tx->send(static_cast<const void *>(nullptr), 0, md, 0.1) == 0);

    const std::vector<FakeWriteCall> &writes = fakeSoapyState().writeCalls;
    CHECK(writes.size() == 1);
    if (writes.size() == 1)
    {
        CHECK((writes[0].flags & SOAPY_SDR_END_BURST) != 0);
        CHECK((writes[0].flags & SOAPY_SDR_HAS_TIME) != 0);
    }
}

static void test_zero_length_send_without_metadata_does_not_write()
{
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    uhd::tx_streamer::sptr tx = dev->get_tx_stream(uhd::stream_args_t("fc32"));
    fakeSoapyState().resetCounters();

    uhd::tx_metadata_t md;
    CHECK(tx->send(static_cast<const void *>(nullptr), 0, md, 0.1) == 0);
    CHECK(fakeSoapyState().writeCalls.empty());
}

int main()
{
    test_zero_length_end_of_burst_is_forwarded();
    test_zero_length_timed_end_of_burst_carries_time();
    test_zero_length_send_without_metadata_does_not_write();
    return finishTests();
}
