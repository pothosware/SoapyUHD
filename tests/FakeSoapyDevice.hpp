// Copyright (c) 2026 SoapyUHD contributors
// SPDX-License-Identifier: GPL-3.0
//
// An in-process Soapy driver used to exercise UHDSoapyDevice.cpp without hardware.
// Include this header from exactly one translation unit per test executable:
// it registers the "soapyuhd_test" driver with the SoapySDR registry.

#pragma once
#include <SoapySDR/Device.hpp>
#include <SoapySDR/Registry.hpp>
#include <uhd/types/device_addr.hpp>

#include <algorithm>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#define CHECK(cond) do { \
    if (!(cond)) { \
        std::cerr << "FAIL: " #cond " at " << __FILE__ << ":" << __LINE__ << "\n"; \
        ++fakeSoapyState().failures; \
    } \
} while (0)

static const char FAKE_DRIVER_NAME[] = "soapyuhd_test";

struct FakeWriteCall
{
    size_t numElems;
    int flags;
};

/***********************************************************************
 * Process-wide state shared between the fake driver and the tests
 **********************************************************************/
struct FakeSoapyState
{
    int failures = 0;
    int liveDevices = 0;
    int liveStreams = 0;
    int activateCalls = 0;
    int deactivateCalls = 0;
    std::vector<FakeWriteCall> writeCalls;

    //readStreamStatus behavior: SOAPY_SDR_NOT_SUPPORTED defers to the base class
    int statusRet = SOAPY_SDR_NOT_SUPPORTED;
    int statusFlags = 0;

    void resetCounters(void)
    {
        activateCalls = 0;
        deactivateCalls = 0;
        writeCalls.clear();
        statusRet = SOAPY_SDR_NOT_SUPPORTED;
        statusFlags = 0;
    }
};

static FakeSoapyState &fakeSoapyState(void)
{
    static FakeSoapyState state;
    return state;
}

static int finishTests(void)
{
    const int failures = fakeSoapyState().failures;
    if (failures == 0)
    {
        std::cout << "All tests passed.\n";
        return 0;
    }
    std::cerr << failures << " check(s) FAILED.\n";
    return 1;
}

/***********************************************************************
 * The fake device: one RX and one TX channel, streams always succeed
 **********************************************************************/
class FakeSoapyDevice : public SoapySDR::Device
{
public:
    FakeSoapyDevice(void)
    {
        fakeSoapyState().liveDevices++;
    }

    ~FakeSoapyDevice(void)
    {
        fakeSoapyState().liveDevices--;
    }

    std::string getDriverKey(void) const override
    {
        return FAKE_DRIVER_NAME;
    }

    std::string getHardwareKey(void) const override
    {
        return "FakeHardware";
    }

    size_t getNumChannels(const int) const override
    {
        return 1;
    }

    void setFrontendMapping(const int, const std::string &mapping) override
    {
        if (mapping == "bad") throw std::runtime_error("FakeSoapyDevice: bad frontend mapping");
    }

    void setSampleRate(const int dir, const size_t, const double rate) override
    {
        _rates[dir] = rate;
    }

    double getSampleRate(const int dir, const size_t) const override
    {
        auto it = _rates.find(dir);
        return (it == _rates.end()) ? 0.0 : it->second;
    }

    SoapySDR::Stream *setupStream(
        const int, const std::string &, const std::vector<size_t> &, const SoapySDR::Kwargs &) override
    {
        fakeSoapyState().liveStreams++;
        return reinterpret_cast<SoapySDR::Stream *>(new int(0));
    }

    void closeStream(SoapySDR::Stream *stream) override
    {
        fakeSoapyState().liveStreams--;
        delete reinterpret_cast<int *>(stream);
    }

    size_t getStreamMTU(SoapySDR::Stream *) const override
    {
        return 1024;
    }

    int activateStream(SoapySDR::Stream *, const int, const long long, const size_t) override
    {
        fakeSoapyState().activateCalls++;
        return 0;
    }

    int deactivateStream(SoapySDR::Stream *, const int, const long long) override
    {
        fakeSoapyState().deactivateCalls++;
        return 0;
    }

    int readStream(
        SoapySDR::Stream *, void * const *, const size_t numElems,
        int &flags, long long &, const long) override
    {
        flags = 0;
        return int(std::min<size_t>(numElems, 1024));
    }

    int writeStream(
        SoapySDR::Stream *, const void * const *, const size_t numElems,
        int &flags, const long long, const long) override
    {
        fakeSoapyState().writeCalls.push_back(FakeWriteCall{numElems, flags});
        return int(numElems);
    }

    int readStreamStatus(
        SoapySDR::Stream *stream, size_t &chanMask, int &flags,
        long long &timeNs, const long timeoutUs) override
    {
        const FakeSoapyState &state = fakeSoapyState();
        if (state.statusRet == SOAPY_SDR_NOT_SUPPORTED)
        {
            return SoapySDR::Device::readStreamStatus(stream, chanMask, flags, timeNs, timeoutUs);
        }
        chanMask = 1;
        flags = state.statusFlags;
        timeNs = 0;
        return state.statusRet;
    }

private:
    std::map<int, double> _rates;
};

/***********************************************************************
 * Registration
 **********************************************************************/
static SoapySDR::KwargsList findFakeSoapyDevice(const SoapySDR::Kwargs &)
{
    SoapySDR::Kwargs result;
    result["driver"] = FAKE_DRIVER_NAME;
    result["label"] = "Fake Soapy device";
    result["serial"] = "FAKE0001";
    return SoapySDR::KwargsList(1, result);
}

static SoapySDR::Device *makeFakeSoapyDevice(const SoapySDR::Kwargs &)
{
    return new FakeSoapyDevice();
}

static SoapySDR::Registry registerFakeSoapyDevice(
    FAKE_DRIVER_NAME, &findFakeSoapyDevice, &makeFakeSoapyDevice, SOAPY_SDR_ABI_VERSION);

static uhd::device_addr_t fakeDeviceArgs(void)
{
    uhd::device_addr_t args;
    args["type"] = "soapy";
    args["driver"] = FAKE_DRIVER_NAME;
    return args;
}
