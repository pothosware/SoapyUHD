// Copyright (c) 2014-2017 Josh Blum
// SPDX-License-Identifier: GPL-3.0

#pragma once
#include <SoapySDR/Types.hpp>
#include <SoapySDR/Version.hpp> //feature constants
#include <uhd/types/device_addr.hpp>
#include <uhd/types/ranges.hpp>
#include <uhd/types/sensors.hpp>
#include <cmath>
#include <vector>

#define SOAPY_UHD_NO_DEEPER "soapy_uhd_no_deeper"

//UHD log component for messages forwarded from SoapySDR into UHD
#define SOAPY_UHD_LOG_COMPONENT "UHDSoapyDevice"

/***********************************************************************
 * Helpful type conversions
 **********************************************************************/
static inline SoapySDR::Kwargs dictToKwargs(const uhd::device_addr_t &addr)
{
    SoapySDR::Kwargs kwargs;
    const std::vector<std::string> keys = addr.keys();
    for (size_t i = 0; i < keys.size(); i++)
    {
        kwargs[keys[i]] = addr[keys[i]];
    }
    return kwargs;
}

static inline uhd::device_addr_t kwargsToDict(const SoapySDR::Kwargs &kwargs)
{
    uhd::device_addr_t addr;
    for (SoapySDR::Kwargs::const_iterator it = kwargs.begin(); it != kwargs.end(); ++it)
    {
        addr[it->first] = it->second;
    }
    return addr;
}

static inline SoapySDR::RangeList metaRangeToRangeList(const uhd::meta_range_t &metaRange)
{
    SoapySDR::RangeList out;
    for (size_t i = 0; i < metaRange.size(); i++)
    {
        out.push_back(SoapySDR::Range(metaRange[i].start(), metaRange[i].stop(), metaRange[i].step()));
    }
    return out;
}

static inline uhd::meta_range_t rangeListToMetaRange(const SoapySDR::RangeList &ranges)
{
    uhd::meta_range_t out;
    for (size_t i = 0; i < ranges.size(); i++)
    {
        out.push_back(uhd::range_t(ranges[i].minimum(), ranges[i].maximum(), ranges[i].step()));
    }
    if (out.empty()) out.push_back(uhd::range_t(0.0));
    return out;
}

static inline SoapySDR::Range metaRangeToRange(const uhd::meta_range_t &metaRange)
{
    return SoapySDR::Range(metaRange.start(), metaRange.stop(), metaRange.step());
}

static inline uhd::meta_range_t numberListToMetaRange(const std::vector<double> &nums)
{
    uhd::meta_range_t out;
    for (size_t i = 0; i < nums.size(); i++)
    {
        out.push_back(uhd::range_t(nums[i]));
    }
    if (out.empty()) out.push_back(uhd::range_t(0.0));
    return out;
}

static inline std::vector<double> metaRangeToNumericList(const uhd::meta_range_t &metaRange)
{
    std::vector<double> out;

    //in this case, the bounds are in element 0
    if (metaRange.size() == 1)
    {
        out.push_back(metaRange[0].start());
        out.push_back(metaRange[0].stop());
        return out;
    }

    for (size_t i = 0; i < metaRange.size(); i++)
    {
        //in these cases start == stop
        out.push_back(metaRange[i].start());
    }
    return out;
}

/*!
 * Sample-rate range of a device that re-picks its master clock rate for every
 * requested sample rate (UHD "auto_tick_rate", used by the B2xx family).
 *
 * UHD's get_rx_rates()/get_tx_rates() only describe the rates reachable at the
 * *current* master clock. Under auto_tick_rate the device instead picks
 * mcr = rate * 2^k (the largest power of two keeping mcr <= mcrMax / numChans),
 * then decimates by 2^k. A rate is reachable when that 2^k does not exceed the
 * DSP's maximum decimation.
 *
 * Measured on a B206mini (mcrRange 0.22-61.44 MHz, max decimation 512):
 * 61.44 MSps works, 62.5 kSps works, 31.25 kSps is coerced up to 62.5 kSps.
 *
 * \param mcrRange master clock rates the device supports
 * \param dspRates rates reachable at currentMcr, from get_rx_rates()/get_tx_rates()
 * \param currentMcr master clock rate that dspRates was computed for
 * \param numChans number of channels sharing the master clock
 * \return a single continuous range of reachable sample rates
 */
static inline SoapySDR::RangeList autoTickRateRange(
    const uhd::meta_range_t &mcrRange,
    const uhd::meta_range_t &dspRates,
    const double currentMcr,
    const size_t numChans)
{
    if (dspRates.start() <= 0.0 or numChans == 0) return metaRangeToRangeList(dspRates);

    const double maxTick = mcrRange.stop() / numChans;
    const double maxDecim = currentMcr / dspRates.start();

    // Rates at or below maxTick / (2 * maxDecim) need decimation 2 * maxDecim and get
    // coerced. UHD rounds the rate to whole Hz first, so start one Hz above that bound.
    const double minRate = std::floor(maxTick / (2.0 * maxDecim)) + 1.0;

    SoapySDR::RangeList out;
    out.push_back(SoapySDR::Range(minRate, maxTick));
    return out;
}

static inline uhd::meta_range_t rangeToMetaRange(const SoapySDR::Range &range, double step = 0.0)
{
    //use range.step() if initialized to non-zero
    if (range.step() != 0.0) step = range.step();

    return uhd::meta_range_t(range.minimum(), range.maximum(), step);
}

static inline SoapySDR::ArgInfo sensorToArgInfo(const uhd::sensor_value_t &sensor, const std::string &key)
{
    SoapySDR::ArgInfo argInfo;
    argInfo.key = key;
    argInfo.value = sensor.value;
    argInfo.name = sensor.name;
    argInfo.units = sensor.unit;
    switch (sensor.type)
    {
    case uhd::sensor_value_t::BOOLEAN: argInfo.type = SoapySDR::ArgInfo::BOOL; break;
    case uhd::sensor_value_t::INTEGER: argInfo.type = SoapySDR::ArgInfo::INT; break;
    case uhd::sensor_value_t::REALNUM: argInfo.type = SoapySDR::ArgInfo::FLOAT; break;
    case uhd::sensor_value_t::STRING: argInfo.type = SoapySDR::ArgInfo::STRING; break;
    }
    return argInfo;
}

static inline uhd::sensor_value_t argInfoToSensor(const SoapySDR::ArgInfo &argInfo, const std::string &value)
{
    switch (argInfo.type)
    {
    case SoapySDR::ArgInfo::BOOL: return uhd::sensor_value_t(argInfo.name, value == "true", argInfo.units, argInfo.units);
    case SoapySDR::ArgInfo::INT: return uhd::sensor_value_t(argInfo.name, atoi(value.c_str()), argInfo.units);
    case SoapySDR::ArgInfo::FLOAT: return uhd::sensor_value_t(argInfo.name, atof(value.c_str()), argInfo.units);
    case SoapySDR::ArgInfo::STRING: return uhd::sensor_value_t(argInfo.name, value, argInfo.units);
    }
    return uhd::sensor_value_t(argInfo.name, value, argInfo.units);
}
