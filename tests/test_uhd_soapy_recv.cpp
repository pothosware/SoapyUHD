// Copyright (c) 2026 SoapyUHD contributors
// SPDX-License-Identifier: GPL-3.0
//
// recv() must honor its timeout for the whole call and report errors like UHD:
// samples received before a timeout are returned without an error, and every
// failure from the driver sets an error code.

#include "UHDSoapyDevice.cpp"
#include "FakeSoapyDevice.hpp"

#include <chrono>
#include <complex>
#include <functional>
#include <thread>

using ReadHook = std::function<int(size_t numElems, int &flags, long timeoutUs)>;
static ReadHook readHook;

class ScriptedRxSoapyDevice : public FakeSoapyDevice
{
public:
    int readStream(
        SoapySDR::Stream *, void * const *, const size_t numElems,
        int &flags, long long &timeNs, const long timeoutUs) override
    {
        flags = 0;
        timeNs = 0;
        return readHook(numElems, flags, timeoutUs);
    }
};

static SoapySDR::KwargsList findScriptedRxSoapyDevice(const SoapySDR::Kwargs &)
{
    SoapySDR::Kwargs result;
    result["driver"] = "soapyuhd_test_rx";
    return SoapySDR::KwargsList(1, result);
}

static SoapySDR::Device *makeScriptedRxSoapyDevice(const SoapySDR::Kwargs &)
{
    return new ScriptedRxSoapyDevice();
}

static SoapySDR::Registry registerScriptedRxSoapyDevice(
    "soapyuhd_test_rx", &findScriptedRxSoapyDevice, &makeScriptedRxSoapyDevice, SOAPY_SDR_ABI_VERSION);

struct RecvResult
{
    size_t numSamps;
    uhd::rx_metadata_t md;
    double elapsed;
};

static RecvResult recvWith(const ReadHook &hook, const size_t numSamps, const double timeout)
{
    readHook = hook;
    uhd::device_addr_t args = fakeDeviceArgs();
    args["driver"] = "soapyuhd_test_rx";
    uhd::device::sptr dev = makeUHDSoapyDevice(args);
    uhd::rx_streamer::sptr rx = dev->get_rx_stream(uhd::stream_args_t("fc32"));

    std::vector<std::complex<float>> buff(numSamps);
    RecvResult result;
    const auto start = std::chrono::steady_clock::now();
    result.numSamps = rx->recv(&buff.front(), buff.size(), result.md, timeout);
    result.elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    return result;
}

static void test_timeout_applies_to_whole_call()
{
    //a driver that delivers one sample every 20 ms
    const RecvResult r = recvWith([](size_t, int &, long) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        return 1;
    }, 1000, 0.1);
    std::cout << "slow driver: " << r.numSamps << " samples in " << r.elapsed << " s\n";
    CHECK(r.elapsed < 0.3);
    CHECK(r.numSamps > 0);
    CHECK(r.md.error_code == uhd::rx_metadata_t::ERROR_CODE_NONE);
}

static void test_timeout_after_samples_is_not_an_error()
{
    int calls = 0;
    const RecvResult r = recvWith([&calls](size_t, int &, long) {
        return (calls++ == 0) ? 10 : SOAPY_SDR_TIMEOUT;
    }, 100, 0.1);
    CHECK(r.numSamps == 10);
    CHECK(r.md.error_code == uhd::rx_metadata_t::ERROR_CODE_NONE);
}

static void test_timeout_without_samples_is_timeout()
{
    const RecvResult r = recvWith([](size_t, int &, long) {
        return SOAPY_SDR_TIMEOUT;
    }, 100, 0.1);
    CHECK(r.numSamps == 0);
    CHECK(r.md.error_code == uhd::rx_metadata_t::ERROR_CODE_TIMEOUT);
}

static void test_unlisted_error_sets_error_code()
{
    const RecvResult r = recvWith([](size_t, int &, long) {
        return SOAPY_SDR_NOT_SUPPORTED;
    }, 100, 0.1);
    CHECK(r.numSamps == 0);
    CHECK(r.md.error_code != uhd::rx_metadata_t::ERROR_CODE_NONE);
}

static void test_driver_returning_zero_times_out()
{
    //returns 0 without waiting; gives up after 2 s so a call that never times out still ends
    const auto start = std::chrono::steady_clock::now();
    const RecvResult r = recvWith([start](size_t, int &, long) {
        const auto waited = std::chrono::steady_clock::now() - start;
        return (waited > std::chrono::seconds(2)) ? SOAPY_SDR_TIMEOUT : 0;
    }, 100, 0.1);
    std::cout << "zero-returning driver: recv took " << r.elapsed << " s\n";
    CHECK(r.elapsed < 0.5);
    CHECK(r.numSamps == 0);
    CHECK(r.md.error_code == uhd::rx_metadata_t::ERROR_CODE_TIMEOUT);
}

static void test_full_read_is_unchanged()
{
    const RecvResult r = recvWith([](size_t numElems, int &, long) {
        return int(std::min<size_t>(numElems, 64));
    }, 1000, 0.1);
    CHECK(r.numSamps == 1000);
    CHECK(r.md.error_code == uhd::rx_metadata_t::ERROR_CODE_NONE);
}

int main()
{
    test_timeout_applies_to_whole_call();
    test_timeout_after_samples_is_not_an_error();
    test_timeout_without_samples_is_timeout();
    test_unlisted_error_sets_error_code();
    test_driver_returning_zero_times_out();
    test_full_read_is_unchanged();
    return finishTests();
}
