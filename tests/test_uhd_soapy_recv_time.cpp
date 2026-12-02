// Copyright (c) 2026 SoapyUHD contributors
// SPDX-License-Identifier: GPL-3.0
//
// recv() fills in timestamps for drivers that only time-stamp some reads.
// After samples are dropped (an overflow), that interpolated time is wrong and
// must not be reported until the driver provides a new time.

#include "UHDSoapyDevice.cpp"
#include "FakeSoapyDevice.hpp"

#include <complex>
#include <deque>

struct ReadStep
{
    int ret;
    int flags;
    long long timeNs;
};

static std::deque<ReadStep> readSteps;

class TimedRxSoapyDevice : public FakeSoapyDevice
{
public:
    int readStream(
        SoapySDR::Stream *, void * const *, const size_t,
        int &flags, long long &timeNs, const long) override
    {
        if (readSteps.empty()) return SOAPY_SDR_TIMEOUT;
        const ReadStep step = readSteps.front();
        readSteps.pop_front();
        flags = step.flags;
        timeNs = step.timeNs;
        return step.ret;
    }
};

static SoapySDR::KwargsList findTimedRxSoapyDevice(const SoapySDR::Kwargs &)
{
    SoapySDR::Kwargs result;
    result["driver"] = "soapyuhd_test_rxtime";
    return SoapySDR::KwargsList(1, result);
}

static SoapySDR::Device *makeTimedRxSoapyDevice(const SoapySDR::Kwargs &)
{
    return new TimedRxSoapyDevice();
}

static SoapySDR::Registry registerTimedRxSoapyDevice(
    "soapyuhd_test_rxtime", &findTimedRxSoapyDevice, &makeTimedRxSoapyDevice, SOAPY_SDR_ABI_VERSION);

static std::vector<uhd::rx_metadata_t> recvAll(const std::deque<ReadStep> &steps)
{
    readSteps = steps;
    uhd::device_addr_t args = fakeDeviceArgs();
    args["driver"] = "soapyuhd_test_rxtime";
    uhd::device::sptr dev = makeUHDSoapyDevice(args);
    dev->get_tree()->access<double>("/mboards/0/rx_dsps/0/rate/value").set(1e6);
    uhd::rx_streamer::sptr rx = dev->get_rx_stream(uhd::stream_args_t("fc32"));

    std::vector<uhd::rx_metadata_t> results;
    std::vector<std::complex<float>> buff(100);
    for (size_t i = 0; i < steps.size(); i++)
    {
        uhd::rx_metadata_t md;
        rx->recv(&buff.front(), buff.size(), md, 0.1, true);
        results.push_back(md);
    }
    return results;
}

static void test_time_is_interpolated_between_stamped_reads()
{
    const auto mds = recvAll({{100, SOAPY_SDR_HAS_TIME, 1000000000}, {100, 0, 0}});
    CHECK(mds[0].has_time_spec);
    CHECK(mds[1].has_time_spec);
    CHECK(std::abs(mds[1].time_spec.get_real_secs() - 1.0001) < 1e-9);
}

static void test_no_interpolated_time_after_overflow()
{
    const auto mds = recvAll({{100, SOAPY_SDR_HAS_TIME, 1000000000}, {SOAPY_SDR_OVERFLOW, 0, 0}, {100, 0, 0}});
    CHECK(mds[1].error_code == uhd::rx_metadata_t::ERROR_CODE_OVERFLOW);
    CHECK(not mds[2].has_time_spec);
}

static void test_no_interpolated_time_after_end_abrupt()
{
    const auto mds = recvAll({{100, SOAPY_SDR_HAS_TIME, 1000000000}, {100, SOAPY_SDR_END_ABRUPT, 0}, {100, 0, 0}});
    CHECK(mds[1].error_code == uhd::rx_metadata_t::ERROR_CODE_OVERFLOW);
    //the samples before the abrupt end still get their time
    CHECK(mds[1].has_time_spec);
    CHECK(std::abs(mds[1].time_spec.get_real_secs() - 1.0001) < 1e-9);
    CHECK(not mds[2].has_time_spec);
}

static void test_new_time_after_overflow_is_used()
{
    const auto mds = recvAll({{100, SOAPY_SDR_HAS_TIME, 1000000000}, {SOAPY_SDR_OVERFLOW, 0, 0},
        {100, SOAPY_SDR_HAS_TIME, 2000000000}, {100, 0, 0}});
    CHECK(mds[2].has_time_spec);
    CHECK(mds[3].has_time_spec);
    CHECK(std::abs(mds[3].time_spec.get_real_secs() - 2.0001) < 1e-9);
}

int main()
{
    test_time_is_interpolated_between_stamped_reads();
    test_no_interpolated_time_after_overflow();
    test_no_interpolated_time_after_end_abrupt();
    test_new_time_after_overflow_is_used();
    return finishTests();
}
