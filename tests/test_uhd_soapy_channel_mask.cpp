// Copyright (c) 2026 SoapyUHD contributors
// SPDX-License-Identifier: GPL-3.0
//
// recv_async_msg() must report the channel from a status mask with bits above 31.

#include "UHDSoapyDevice.cpp"
#include "FakeSoapyDevice.hpp"

static const size_t STATUS_CHANNEL = 35;

class WideMaskSoapyDevice : public FakeSoapyDevice
{
public:
    int readStreamStatus(
        SoapySDR::Stream *, size_t &chanMask, int &flags, long long &timeNs, const long) override
    {
        chanMask = size_t(1) << STATUS_CHANNEL;
        flags = 0;
        timeNs = 0;
        return SOAPY_SDR_UNDERFLOW;
    }
};

static SoapySDR::KwargsList findWideMaskSoapyDevice(const SoapySDR::Kwargs &)
{
    SoapySDR::Kwargs result;
    result["driver"] = "soapyuhd_test_mask";
    return SoapySDR::KwargsList(1, result);
}

static SoapySDR::Device *makeWideMaskSoapyDevice(const SoapySDR::Kwargs &)
{
    return new WideMaskSoapyDevice();
}

static SoapySDR::Registry registerWideMaskSoapyDevice(
    "soapyuhd_test_mask", &findWideMaskSoapyDevice, &makeWideMaskSoapyDevice, SOAPY_SDR_ABI_VERSION);

static void test_status_channel_above_31_is_reported()
{
    uhd::device_addr_t args = fakeDeviceArgs();
    args["driver"] = "soapyuhd_test_mask";
    uhd::device::sptr dev = makeUHDSoapyDevice(args);

    uhd::stream_args_t streamArgs("fc32");
    for (size_t ch = 0; ch < 40; ch++) streamArgs.channels.push_back(ch);
    uhd::tx_streamer::sptr tx = dev->get_tx_stream(streamArgs);

    uhd::async_metadata_t md;
    CHECK(tx->recv_async_msg(md, 0.05));
    CHECK(md.channel == STATUS_CHANNEL);
}

int main()
{
    test_status_channel_above_31_is_reported();
    return finishTests();
}
