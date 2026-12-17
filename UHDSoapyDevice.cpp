// Copyright (c) 2015-2020 Josh Blum
// Copyright (c) 2018 Deepwave Digital, Inc.
// SPDX-License-Identifier: GPL-3.0

/***********************************************************************
 * A UHD module that supports Soapy devices within the UHD API.
 **********************************************************************/

#include "TypeHelpers.hpp"
#include <uhd/utils/static.hpp>
#include <uhd/property_tree.hpp>
#include <uhd/version.hpp>
#include <uhd/device.hpp>
#include <uhd/convert.hpp>
#include <uhd/utils/log.hpp>
#include <uhd/types/sensors.hpp>
#include <uhd/types/ranges.hpp>
#include <uhd/usrp/mboard_eeprom.hpp>
#include <uhd/usrp/dboard_eeprom.hpp>
#include <uhd/usrp/subdev_spec.hpp>

#include <SoapySDR/Device.hpp>
#include <SoapySDR/Logger.hpp>

#include <cstdint>
#include <mutex>

#include <limits>
#include <algorithm>
#include <chrono>
#include <cctype>
#include <chrono>
#include <thread>

//Report a positive gain step value for UHD's automatic distribution algorithm.
//This prevents the gain group rounding algorithm from producing zero values.
static const double MIN_GAIN_STEP = 0.1;

/***********************************************************************
 * Custom UHD Device to support Soapy
 **********************************************************************/
class UHDSoapyDevice : public uhd::device
{
public:
    UHDSoapyDevice(const uhd::device_addr_t &args);

    uhd::rx_streamer::sptr get_rx_stream(const uhd::stream_args_t &args);
    uhd::tx_streamer::sptr get_tx_stream(const uhd::stream_args_t &args);
    bool recv_async_msg(uhd::async_metadata_t &, double);

    uhd::time_spec_t get_hardware_time(const std::string &what)
    {
        return uhd::time_spec_t::from_ticks(_device->getHardwareTime(what), 1e9);
    }

    void set_hardware_time(const std::string &what, const uhd::time_spec_t &time)
    {
        _device->setHardwareTime(time.to_ticks(1e9), what);
    }

    uhd::usrp::subdev_spec_t get_frontend_mapping(const int dir)
    {
        //return uhd::usrp::subdev_spec_t(_device->getFrontendMapping(dir));
        uhd::usrp::subdev_spec_t spec;
        for (size_t ch = 0; ch < _device->getNumChannels(dir); ch++)
        {
            const std::string chName(std::to_string(ch));
            spec.push_back(uhd::usrp::subdev_spec_pair_t(chName, chName));
        }

        //spec cant be empty, we make a fake spec for apps work
        if (spec.empty()) spec.push_back(uhd::usrp::subdev_spec_pair_t("0", "0"));

        return spec;
    }

    void set_frontend_mapping(const int, const uhd::usrp::subdev_spec_t &)
    {
        //there is no translation from spec to frontend map
        //however, frontend map can be set by device args
        //_device->setFrontendMapping(dir, spec.to_string());
    }

    uhd::meta_range_t get_freq_range(const int dir, const size_t chan, const std::string &name)
    {
        return rangeListToMetaRange(_device->getFrequencyRange(dir, chan, name));
    }

    void stash_tune_args(const int dir, const size_t chan, const uhd::device_addr_t &args)
    {
        _tuneArgsStash[dir][chan] = dictToKwargs(args);
    }

    std::map<int, std::map<size_t, SoapySDR::Kwargs> > _tuneArgsStash;

    void set_frequency(const int dir, const size_t chan, const std::string &name, const double freq)
    {
        _device->setFrequency(dir, chan, name, freq, _tuneArgsStash[dir][chan]);
    }

    uhd::meta_range_t get_bw_range(const int dir, const size_t chan)
    {
        return rangeListToMetaRange(_device->getBandwidthRange(dir, chan));
    }

    uhd::meta_range_t get_rate_range(const int dir, const size_t chan)
    {
        return rangeListToMetaRange(_device->getSampleRateRange(dir, chan));
    }

    void set_sample_rate(const int dir, const size_t chan, const double rate)
    {
        _device->setSampleRate(dir, chan, rate);

        //cache the sample rate for the streamer to use
        (*_sampleRates)[dir][chan] = _device->getSampleRate(dir, chan);
    }

    uhd::meta_range_t get_gain_range(const int dir, const size_t chan, const std::string &name)
    {
        return rangeToMetaRange(_device->getGainRange(dir, chan, name), MIN_GAIN_STEP);
    }

    uhd::sensor_value_t get_mboard_sensor(const std::string &name)
    {
        return argInfoToSensor(_device->getSensorInfo(name), _device->readSensor(name));
    }

    uhd::sensor_value_t get_channel_sensor(const int dir, const size_t chan, const std::string &name)
    {
        return argInfoToSensor(_device->getSensorInfo(dir, chan, name), _device->readSensor(dir, chan, name));
    }

    void old_issue_stream_cmd(const size_t chan, const uhd::stream_cmd_t &cmd)
    {
        auto stream = _rx_streamers[chan].lock();
        if (stream) stream->issue_stream_cmd(cmd);
    }

    void setupChannelHooks();
    void setupChannelHooks(const int dir, const size_t chan, const std::string &dirName, const std::string &chName);
    void setupFakeChannelHooks(const int dir, const size_t chan, const std::string &dirName, const std::string &chName);

    void set_gpio_attr(const std::string &bank, const std::string &attr, const std::uint32_t value)
    {
        if (attr == "READBACK") return; //readback is never written
        if (attr == "OUT") return _device->writeGPIO(bank, value);
        if (attr == "DDR") return _device->writeGPIODir(bank, value);
        return _device->writeGPIO(bank+":"+attr, value);
    }

    std::uint32_t get_gpio_attr(const std::string &bank, const std::string &attr)
    {
        if (attr == "READBACK") return _device->readGPIO(bank);
        if (attr == "OUT") return _device->readGPIO(bank); //usually OUT is cached output setting
        if (attr == "DDR") return _device->readGPIODir(bank);
        return _device->readGPIO(bank+":"+attr);
    }

private:
    std::shared_ptr<SoapySDR::Device> _device;

    //shared with rx streamers, which may outlive this object
    std::shared_ptr<std::map<int, std::map<size_t, double>>> _sampleRates;

    //stash streamers to implement old-style issue stream cmd and async message
    std::map<size_t, std::weak_ptr<uhd::rx_streamer> > _rx_streamers;
    std::map<size_t, std::weak_ptr<uhd::tx_streamer> > _tx_streamers;
};

/***********************************************************************
 * Factory and initialization
 **********************************************************************/
static std::mutex &suMutexMaker(void)
{
    static std::mutex m;
    return m;
}

static void unmakeSoapyDevice(SoapySDR::Device *device)
{
    std::lock_guard<std::mutex> l(suMutexMaker());
    SoapySDR::Device::unmake(device);
}

static std::shared_ptr<SoapySDR::Device> makeSoapyDevice(const uhd::device_addr_t &args)
{
    SoapySDR::Device *device = nullptr;
    {
        std::lock_guard<std::mutex> l(suMutexMaker());
        device = SoapySDR::Device::make(dictToKwargs(args));
    }
    return std::shared_ptr<SoapySDR::Device>(device, &unmakeSoapyDevice);
}

UHDSoapyDevice::UHDSoapyDevice(const uhd::device_addr_t &args):
    _device(makeSoapyDevice(args)),
    _sampleRates(std::make_shared<std::map<int, std::map<size_t, double>>>())
{

    //optional frontend map args
    if (args.has_key("rx_map")) _device->setFrontendMapping(SOAPY_SDR_RX, args.get("rx_map"));
    if (args.has_key("tx_map")) _device->setFrontendMapping(SOAPY_SDR_TX, args.get("tx_map"));

    //setup property tree
    _tree = uhd::property_tree::make();
    const uhd::fs_path mb_path = "/mboards/0";
    _tree->create<std::string>("/name").set(_device->getDriverKey());
    _tree->create<std::string>(mb_path / "name").set(_device->getHardwareKey());

    //mb eeprom filled with hardware info
    uhd::usrp::mboard_eeprom_t mb_eeprom;
    const uhd::device_addr_t hardware_info(kwargsToDict(_device->getHardwareInfo()));
    for(const std::string &key : hardware_info.keys()) mb_eeprom[key] = hardware_info[key];
    _tree->create<uhd::usrp::mboard_eeprom_t>(mb_path / "eeprom").set(mb_eeprom);

    //the frontend mapping
    _tree->create<uhd::usrp::subdev_spec_t>(mb_path / "rx_subdev_spec")
        .set_publisher([this]() { return get_frontend_mapping(SOAPY_SDR_RX); })
        .add_desired_subscriber([this](auto&& v) { return set_frontend_mapping(SOAPY_SDR_RX, std::forward<decltype(v)>(v)); });
    _tree->create<uhd::usrp::subdev_spec_t>(mb_path / "tx_subdev_spec")
        .set_publisher([this]() { return get_frontend_mapping(SOAPY_SDR_TX); })
        .add_desired_subscriber([this](auto&& v) { return set_frontend_mapping(SOAPY_SDR_TX, std::forward<decltype(v)>(v)); });

    //timed command support
    _tree->create<uhd::time_spec_t>(mb_path / "time" / "cmd")
        .add_desired_subscriber([this](auto&& v) { return set_hardware_time("CMD", std::forward<decltype(v)>(v)); });
    _tree->create<double>(mb_path / "tick_rate")
        .set_publisher([d=_device]() { return d->getMasterClockRate(); })
        .add_desired_subscriber([d=_device](auto&& v) { return d->setMasterClockRate(std::forward<decltype(v)>(v)); });

    //hardware time support
    _tree->create<uhd::time_spec_t>(mb_path / "time" / "now")
        .set_publisher([this]() { return get_hardware_time(""); })
        .add_desired_subscriber([this](auto&& v) { return set_hardware_time("", std::forward<decltype(v)>(v)); });
    _tree->create<uhd::time_spec_t>(mb_path / "time" / "pps")
        .set_publisher([this]() { return get_hardware_time("PPS"); })
        .add_desired_subscriber([this](auto&& v) { return set_hardware_time("PPS", std::forward<decltype(v)>(v)); });

    //clock and time sources
    _tree->create<std::vector<std::string> >(mb_path / "clock_source"/ "options")
        .set_publisher([d=_device]() { return d->listClockSources(); });
    _tree->create<std::string>(mb_path / "clock_source" / "value")
        .set_publisher([d=_device]() { return d->getClockSource(); })
        .add_desired_subscriber([d=_device](auto&& v) { return d->setClockSource(std::forward<decltype(v)>(v)); });
    _tree->create<std::vector<std::string> >(mb_path / "time_source"/ "options")
        .set_publisher([d=_device]() { return d->listTimeSources(); });
    _tree->create<std::string>(mb_path / "time_source" / "value")
        .set_publisher([d=_device]() { return d->getTimeSource(); })
        .add_desired_subscriber([d=_device](auto&& v) { return d->setTimeSource(std::forward<decltype(v)>(v)); });

    //mboard sensors
    _tree->create<int>(mb_path / "sensors"); //ensure this path exists
    for(const std::string &name : _device->listSensors())
    {
        _tree->create<uhd::sensor_value_t>(mb_path / "sensors" / name)
            .set_publisher([this, name]() { return get_mboard_sensor(name); });
    }

    //gpio banks
    for(const std::string &bank : _device->listGPIOBanks())
    {
        std::vector<std::string> attrs;
        attrs.push_back("CTRL");
        attrs.push_back("DDR");
        attrs.push_back("OUT");
        attrs.push_back("ATR_0X");
        attrs.push_back("ATR_RX");
        attrs.push_back("ATR_TX");
        attrs.push_back("ATR_XX");
        attrs.push_back("READBACK");
        for(const std::string &attr : attrs)
        {
            _tree->create<std::uint32_t>(mb_path / "gpio" / bank / attr)
                .add_desired_subscriber([this, bank, attr](auto&& v) { return set_gpio_attr(bank, attr, std::forward<decltype(v)>(v)); })
                .set_publisher([this, bank, attr]() { return get_gpio_attr(bank, attr); });
        }
    }

    //setup channel and frontend hooks
    this->setupChannelHooks();
}

void UHDSoapyDevice::setupChannelHooks()
{
    static const std::string kRxDirName = "rx";
    static const std::string kTxDirName = "tx";
    const size_t numRxChannels = _device->getNumChannels(SOAPY_SDR_RX);
    const size_t numTxChannels = _device->getNumChannels(SOAPY_SDR_TX);

    //We have to build up the same number of TX and RX channels to make UHD
    //happy. If there are less channels in one direction than another, we fill
    //in the direction with dummy channels.
    const size_t numChannels = std::max(numRxChannels, numTxChannels);

    for (size_t ch = 0; ch < numChannels; ch++)
    {
        const std::string chName(std::to_string(ch));
        if (ch < numRxChannels)
            this->setupChannelHooks(SOAPY_SDR_RX, ch, kRxDirName, chName);
        else
            this->setupFakeChannelHooks(SOAPY_SDR_RX, ch, kRxDirName, chName);

        if (ch < numTxChannels)
            this->setupChannelHooks(SOAPY_SDR_TX, ch, kTxDirName, chName);
        else
            this->setupFakeChannelHooks(SOAPY_SDR_TX, ch, kTxDirName, chName);
    }
}

void UHDSoapyDevice::setupChannelHooks(const int dir, const size_t chan, const std::string &dirName, const std::string &chName)
{
    const uhd::fs_path mb_path = "/mboards/0";
    const uhd::fs_path rf_fe_path = mb_path / "dboards" / chName / (dirName+"_frontends") / chName;
    const uhd::fs_path dsp_path = mb_path / (dirName+"_dsps") / chName;
    const uhd::fs_path codec_path = mb_path / (dirName+"_codecs") / chName;

    _tree->create<std::string>(codec_path / "name").set("Soapy"+std::string((dir==SOAPY_SDR_RX)?"ADC":"DAC"));
    _tree->create<int>(codec_path / "gains"); //empty, gains in frontend
    _tree->create<int>(rf_fe_path / "gains"); //in case its empty
    _tree->create<std::string>(rf_fe_path / "name").set("SoapyRF");
    _tree->create<std::string>(rf_fe_path / "connection").set("IQ");

    //names of the tunable components
    const std::vector<std::string> comps = _device->listFrequencies(dir, chan);
    const std::string rfCompName = (comps.size()>0)?comps.at(0):"RF";
    const std::string bbCompName = (comps.size()>1)?comps.at(1):"";

    //samp rate
    _tree->create<uhd::meta_range_t>(dsp_path / "rate" / "range")
        .set_publisher([this, dir, chan]() { return get_rate_range(dir, chan); });
    _tree->create<double>(dsp_path / "rate" / "value")
        .set_publisher([d=_device, dir, chan]() { return d->getSampleRate(dir, chan); })
        .add_desired_subscriber([this, dir, chan](auto&& v) { return set_sample_rate(dir, chan, std::forward<decltype(v)>(v)); });

    //dsp freq (when there is no tunable cordic)
    if (bbCompName.empty())
    {
        _tree->create<double>(dsp_path / "freq" / "value").set(0.0);
        _tree->create<uhd::meta_range_t>(dsp_path / "freq" / "range").set(uhd::meta_range_t(0.0, 0.0));
    }
    //dsp freq
    else
    {
        _tree->create<double>(dsp_path / "freq" / "value")
            .set_publisher([d=_device, dir, chan, bbCompName]() { return d->getFrequency(dir, chan, bbCompName); })
            .add_desired_subscriber([this, dir, chan, bbCompName](auto&& v) { return set_frequency(dir, chan, bbCompName, std::forward<decltype(v)>(v)); });
        _tree->create<uhd::meta_range_t>(dsp_path / "freq" / "range")
            .set_publisher([this, dir, chan, bbCompName]() { return get_freq_range(dir, chan, bbCompName); });
    }

    //old style stream cmd
    if (dir == SOAPY_SDR_RX)
    {
        _tree->create<uhd::stream_cmd_t>(dsp_path / "stream_cmd")
            .add_desired_subscriber([this, chan](auto&& v) { return old_issue_stream_cmd(chan, std::forward<decltype(v)>(v)); });
    }

    //frontend sensors
    _tree->create<int>(rf_fe_path / "sensors"); //ensure this path exists
    for(const std::string &name : _device->listSensors(dir, chan))
    {
        //install the sensor
        _tree->create<uhd::sensor_value_t>(rf_fe_path / "sensors" / name)
            .set_publisher([this, dir, chan, name]() { return get_channel_sensor(dir, chan, name); });
    }

    //dummy eeprom values
    if (dir == SOAPY_SDR_RX)
    {
        _tree->create<uhd::usrp::dboard_eeprom_t>(mb_path / "dboards" / chName / "rx_eeprom")
            .set(uhd::usrp::dboard_eeprom_t());
    }
    else
    {
        _tree->create<uhd::usrp::dboard_eeprom_t>(mb_path / "dboards" / chName / "tx_eeprom")
            .set(uhd::usrp::dboard_eeprom_t());
        _tree->create<uhd::usrp::dboard_eeprom_t>(mb_path / "dboards" / chName / "gdb_eeprom")
            .set(uhd::usrp::dboard_eeprom_t());
    }

    //gains
    for(const std::string &name : _device->listGains(dir, chan))
    {
        _tree->create<uhd::meta_range_t>(rf_fe_path / "gains" / name / "range")
            .set_publisher([this, dir, chan, name]() { return get_gain_range(dir, chan, name); });
        _tree->create<double>(rf_fe_path / "gains" / name / "value")
            .set_publisher([d=_device, dir, chan, name]() { return d->getGain(dir, chan, name); })
            .add_desired_subscriber([d=_device, dir, chan, name](auto&& v) { return d->setGain(dir, chan, name, std::forward<decltype(v)>(v)); });
    }

    //agc
    _tree->create<bool>(rf_fe_path / "gain" / "agc" / "enable")
        .set_publisher([d=_device, dir, chan]() { return d->getGainMode(dir, chan); })
        .add_desired_subscriber([d=_device, dir, chan](auto&& v) { return d->setGainMode(dir, chan, std::forward<decltype(v)>(v)); });

    //freq
    _tree->create<double>(rf_fe_path / "freq" / "value")
        .set_publisher([d=_device, dir, chan, rfCompName]() { return d->getFrequency(dir, chan, rfCompName); })
        .add_desired_subscriber([this, dir, chan, rfCompName](auto&& v) { return set_frequency(dir, chan, rfCompName, std::forward<decltype(v)>(v)); });
    _tree->create<uhd::meta_range_t>(rf_fe_path / "freq" / "range")
        .set_publisher([this, dir, chan, rfCompName]() { return get_freq_range(dir, chan, rfCompName); });
    _tree->create<bool>(rf_fe_path / "use_lo_offset").set(false);
    _tree->create<uhd::device_addr_t>(rf_fe_path / "tune_args")
        .add_desired_subscriber([this, dir, chan](auto&& v) { return stash_tune_args(dir, chan, std::forward<decltype(v)>(v)); });

    //ant
    _tree->create<std::vector<std::string> >(rf_fe_path / "antenna" / "options")
        .set_publisher([d=_device, dir, chan]() { return d->listAntennas(dir, chan); });
    _tree->create<std::string>(rf_fe_path / "antenna" / "value")
        .set_publisher([d=_device, dir, chan]() { return d->getAntenna(dir, chan); })
        .add_desired_subscriber([d=_device, dir, chan](auto&& v) { return d->setAntenna(dir, chan, std::forward<decltype(v)>(v)); });

    //bw
    _tree->create<double>(rf_fe_path / "bandwidth" / "value")
        .set_publisher([d=_device, dir, chan]() { return d->getBandwidth(dir, chan); })
        .add_desired_subscriber([d=_device, dir, chan](auto&& v) { return d->setBandwidth(dir, chan, std::forward<decltype(v)>(v)); });
    _tree->create<uhd::meta_range_t>(rf_fe_path / "bandwidth" / "range")
        .set_publisher([this, dir, chan]() { return get_bw_range(dir, chan); });

    //corrections
    if (_device->hasDCOffsetMode(dir, chan))
    {
        _tree->create<bool>(rf_fe_path / "dc_offset" / "enable")
            .set_publisher([d=_device, dir, chan]() { return d->getDCOffsetMode(dir, chan); })
            .add_desired_subscriber([d=_device, dir, chan](auto&& v) { return d->setDCOffsetMode(dir, chan, std::forward<decltype(v)>(v)); });
    }

    if (_device->hasDCOffset(dir, chan))
    {
        _tree->create<std::complex<double>>(rf_fe_path / "dc_offset" / "value")
            .set_publisher([d=_device, dir, chan]() { return d->getDCOffset(dir, chan); })
            .add_desired_subscriber([d=_device, dir, chan](auto&& v) { return d->setDCOffset(dir, chan, std::forward<decltype(v)>(v)); });
    }

    if (_device->hasIQBalance(dir, chan))
    {
        _tree->create<std::complex<double>>(rf_fe_path / "iq_balance" / "value")
            .set_publisher([d=_device, dir, chan]() { return d->getIQBalance(dir, chan); })
            .add_desired_subscriber([d=_device, dir, chan](auto&& v) { return d->setIQBalance(dir, chan, std::forward<decltype(v)>(v)); });
    }

    if (_device->hasIQBalanceMode(dir, chan))
    {
        _tree->create<bool>(rf_fe_path / "iq_balance" / "enable")
            .set_publisher([d=_device, dir, chan]() { return d->getIQBalanceMode(dir, chan); })
            .add_desired_subscriber([d=_device, dir, chan](auto&& v) { return d->setIQBalanceMode(dir, chan, std::forward<decltype(v)>(v)); });
    }
}

void UHDSoapyDevice::setupFakeChannelHooks(const int dir, const size_t /*chan*/, const std::string &dirName, const std::string &chName)
{
    const uhd::fs_path mb_path = "/mboards/0";
    const uhd::fs_path rf_fe_path = mb_path / "dboards" / chName / (dirName+"_frontends") / chName;
    const uhd::fs_path dsp_path = mb_path / (dirName+"_dsps") / chName;
    const uhd::fs_path codec_path = mb_path / (dirName+"_codecs") / chName;

    _tree->create<std::string>(codec_path / "name").set("None");
    _tree->create<int>(codec_path / "gains"); //empty, gains in frontend
    _tree->create<int>(rf_fe_path / "gains"); //in case its empty
    _tree->create<std::string>(rf_fe_path / "name").set("None");
    _tree->create<std::string>(rf_fe_path / "connection").set("IQ");

    //samp rate
    _tree->create<uhd::meta_range_t>(dsp_path / "rate" / "range").set(uhd::meta_range_t(0.0, 0.0));
    _tree->create<double>(dsp_path / "rate" / "value").set(0.0);

    //dsp freq
    _tree->create<double>(dsp_path / "freq" / "value").set(0.0);
    _tree->create<uhd::meta_range_t>(dsp_path / "freq" / "range").set(uhd::meta_range_t(0.0, 0.0));

    //frontend sensors
    _tree->create<int>(rf_fe_path / "sensors"); //ensure this path exists

    //dummy eeprom values
    if (dir == SOAPY_SDR_RX)
    {
        _tree->create<uhd::usrp::dboard_eeprom_t>(mb_path / "dboards" / chName / "rx_eeprom")
            .set(uhd::usrp::dboard_eeprom_t());
    }
    else
    {
        _tree->create<uhd::usrp::dboard_eeprom_t>(mb_path / "dboards" / chName / "tx_eeprom")
            .set(uhd::usrp::dboard_eeprom_t());
        _tree->create<uhd::usrp::dboard_eeprom_t>(mb_path / "dboards" / chName / "gdb_eeprom")
            .set(uhd::usrp::dboard_eeprom_t());
    }

    //freq
    _tree->create<double>(rf_fe_path / "freq" / "value").set(0.0);
    _tree->create<uhd::meta_range_t>(rf_fe_path / "freq" / "range").set(uhd::meta_range_t(0.0, 0.0));
    _tree->create<bool>(rf_fe_path / "use_lo_offset").set(false);

    //ant
    _tree->create<std::string>(rf_fe_path / "antenna" / "value").set("");
    _tree->create<std::vector<std::string> >(rf_fe_path / "antenna" / "options").set(std::vector<std::string>());

    //bw
    _tree->create<double>(rf_fe_path / "bandwidth" / "value").set(0.0);
    _tree->create<uhd::meta_range_t>(rf_fe_path / "bandwidth" / "range").set(uhd::meta_range_t(0.0, 0.0));
}

/***********************************************************************
 * RX Streaming
 **********************************************************************/
static SoapySDR::Stream *make_stream(SoapySDR::Device *d, const int direction, const uhd::stream_args_t &args)
{
    //ensure at least one channel selected
    std::vector<size_t> chans = args.channels;
    if (chans.empty()) chans.push_back(0);

    //load keyword args from stream args
    SoapySDR::Kwargs kwargs(dictToKwargs(args.args));

    //fill in WIRE keyword when specified
    if (not args.otw_format.empty() and kwargs.count("WIRE") == 0)
    {
        kwargs["WIRE"] = args.otw_format;
    }

    //the format string
    std::string hostFormat;
    for(const char ch : args.cpu_format)
    {
        if (ch == 'c') hostFormat = "C" + hostFormat;
        else if (ch == 'f') hostFormat += "F";
        else if (ch == 's') hostFormat += "S";
        else if (std::isdigit(ch)) hostFormat += ch;
        else throw std::runtime_error("UHDSoapyDevice::setupStream("+args.cpu_format+") unknown format");
    }

    return d->setupStream(direction, hostFormat, chans, kwargs);
}

class UHDSoapyRxStream : public uhd::rx_streamer
{
public:
    UHDSoapyRxStream(
        std::shared_ptr<SoapySDR::Device> d,
        const uhd::stream_args_t &args,
        std::shared_ptr<const double> sampRate
    ):
        _device(d),
        _stream(make_stream(d.get(), SOAPY_SDR_RX, args)),
        _nchan(std::max<size_t>(1, args.channels.size())),
        _elemSize(uhd::convert::get_bytes_per_item(args.cpu_format)),
        _nextTimeValid(false),
        _sampRate(sampRate)
    {
        _offsetBuffs.resize(_nchan);
    }

    ~UHDSoapyRxStream(void)
    {
        _device->deactivateStream(_stream);
        _device->closeStream(_stream);
    }

    size_t get_num_channels(void) const override
    {
        return _nchan;
    }

    size_t get_max_num_samps(void) const override
    {
        return _device->getStreamMTU(_stream);
    }

    size_t recv(
        const buffs_type &buffs,
        const size_t nsamps_per_buff,
        uhd::rx_metadata_t &md,
        const double timeout = 0.1,
        const bool one_packet = false
    ) override
    {
        size_t total = 0;
        md.reset();

        //the timeout covers the whole call, not each readStream()
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
        long timeoutUs = long(timeout*1e6);
        bool samplesLost = false;

        while (total < nsamps_per_buff)
        {
            int flags = 0;
            if (one_packet) flags |= SOAPY_SDR_ONE_PACKET;
            long long timeNs = 0;
            size_t numElems = (nsamps_per_buff-total);
            for (size_t i = 0; i < _nchan; i++) _offsetBuffs[i] = ((char *)buffs[i]) + total*_elemSize;
            int ret = _device->readStream(_stream, &(_offsetBuffs[0]), numElems, flags, timeNs, timeoutUs);

            //samples already received are returned without an error
            if (ret == SOAPY_SDR_TIMEOUT and total != 0) break;
            if (ret < 0)
            {
                md.error_code = rx_error_code(ret);
                samplesLost = (ret != SOAPY_SDR_TIMEOUT);
                break;
            }
            total += ret;

            //more fragments always over written by last recv
            md.more_fragments = (flags & SOAPY_SDR_MORE_FRAGMENTS) != 0;

            //apply time if this is the first recv
            if (total == size_t(ret))
            {
                md.has_time_spec = (flags & SOAPY_SDR_HAS_TIME) != 0;
                md.time_spec = uhd::time_spec_t::from_ticks(timeNs, 1e9);
                if (md.has_time_spec)
                {
                    _nextTimeValid = true;
                    _nextTime = md.time_spec;
                }
            }

            //mark end of burst and exit call
            if ((flags & SOAPY_SDR_END_BURST) != 0)
            {
                md.end_of_burst = true;
                break;
            }

            //inline overflow indication
            if ((flags & SOAPY_SDR_END_ABRUPT) != 0)
            {
                md.error_code = uhd::rx_metadata_t::ERROR_CODE_OVERFLOW;
                samplesLost = true;
                break;
            }

            //one pkt mode, end loop
            if (one_packet) break;

            //give the next readStream() only the time that is left
            const double remaining = std::chrono::duration<double>(deadline - std::chrono::steady_clock::now()).count();
            if (remaining <= 0.0)
            {
                if (total == 0) md.error_code = uhd::rx_metadata_t::ERROR_CODE_TIMEOUT;
                break;
            }
            timeoutUs = long(remaining*1e6);
        }

        //time interpolation support
        const double sampRate = *_sampRate;
        if (sampRate != 0.0 and _nextTimeValid)
        {
            //if the metadata does not have a time, use the incremented time
            if (not md.has_time_spec)
            {
                md.has_time_spec = true;
                md.time_spec = _nextTime;
            }

            //increment for the next call
            _nextTime += uhd::time_spec_t::from_ticks(total, sampRate);
        }

        //samples after this call were dropped: wait for the driver to provide a new time
        if (samplesLost) _nextTimeValid = false;

        return total;
    }

    static uhd::rx_metadata_t::error_code_t rx_error_code(const int ret)
    {
        switch (ret)
        {
        case SOAPY_SDR_TIMEOUT: return uhd::rx_metadata_t::ERROR_CODE_TIMEOUT;
        case SOAPY_SDR_CORRUPTION: return uhd::rx_metadata_t::ERROR_CODE_BAD_PACKET;
        case SOAPY_SDR_OVERFLOW: return uhd::rx_metadata_t::ERROR_CODE_OVERFLOW;
        case SOAPY_SDR_TIME_ERROR: return uhd::rx_metadata_t::ERROR_CODE_LATE_COMMAND;
        }
        //stream error, not supported, and any other failure
        return uhd::rx_metadata_t::ERROR_CODE_BROKEN_CHAIN;
    }

    void issue_stream_cmd(const uhd::stream_cmd_t &stream_cmd) override
    {
        int flags = 0;
        if (not stream_cmd.stream_now) flags |= SOAPY_SDR_HAS_TIME;
        long long timeNs = stream_cmd.time_spec.to_ticks(1e9);
        size_t numElems = 0;
        bool activate = true;

        switch(stream_cmd.stream_mode)
        {
        case uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS:
            break;

        case uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS:
            activate = false;
            break;

        case uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE:
            flags |= SOAPY_SDR_END_BURST;
            numElems = stream_cmd.num_samps;
            break;

        case uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_MORE:
            numElems = stream_cmd.num_samps;
            break;
        }

        int ret = 0;
        if (activate) ret = _device->activateStream(_stream, flags, timeNs, numElems);
        else ret = _device->deactivateStream(_stream, flags, timeNs);
        if (ret != 0) throw std::runtime_error("UHDSoapyRxStream::issue_stream_cmd() = " + std::to_string(ret));
    }

    #if UHD_VERSION >= 4080000
    void post_input_action(
        const std::shared_ptr<uhd::rfnoc::action_info>&, const size_t) override
    {
        throw uhd::not_implemented_error("post_input_action is not implemented here!");
    }
    #endif

    #if UHD_VERSION >= 4110000
    uhd::device_addr_t get_stream_info(const size_t /*chan*/) const override
    {
        throw uhd::not_implemented_error("get_stream_info is not implemented here!");
    }
    #endif

private:
    std::shared_ptr<SoapySDR::Device> _device;
    SoapySDR::Stream *_stream;
    const size_t _nchan;
    const size_t _elemSize;
    std::vector<void *> _offsetBuffs;
    bool _nextTimeValid;
    uhd::time_spec_t _nextTime;
    std::shared_ptr<const double> _sampRate;
};

uhd::rx_streamer::sptr UHDSoapyDevice::get_rx_stream(const uhd::stream_args_t &args)
{
    size_t ch = 0; if (not args.channels.empty()) ch = args.channels.front();
    //aliasing constructor: points at one cached rate, keeps the whole cache alive
    std::shared_ptr<const double> sampRate(_sampleRates, &(*_sampleRates)[SOAPY_SDR_RX][ch]);
    uhd::rx_streamer::sptr stream(new UHDSoapyRxStream(_device, args, sampRate));
    for(const size_t ch : args.channels) _rx_streamers[ch] = stream;
    if (args.channels.empty()) _rx_streamers[0] = stream;
    return stream;
}

/***********************************************************************
 * TX Streaming
 **********************************************************************/
class UHDSoapyTxStream : public uhd::tx_streamer
{
public:
    UHDSoapyTxStream(std::shared_ptr<SoapySDR::Device> d, const uhd::stream_args_t &args):
        _active(false),
        _device(d),
        _stream(make_stream(d.get(), SOAPY_SDR_TX, args)),
        _nchan(std::max<size_t>(1, args.channels.size())),
        _elemSize(uhd::convert::get_bytes_per_item(args.cpu_format))
    {
        _offsetBuffs.resize(_nchan);
    }

    ~UHDSoapyTxStream(void)
    {
        if (_active) _device->deactivateStream(_stream);
        _device->closeStream(_stream);
    }

    size_t get_num_channels(void) const override
    {
        return _nchan;
    }

    size_t get_max_num_samps(void) const override
    {
        return _device->getStreamMTU(_stream);
    }

    size_t send(
        const buffs_type &buffs,
        size_t nsamps_per_buff,
        const uhd::tx_metadata_t &md,
        const double timeout = 0.1
    ) override
    {
        //perform activation at the latest/on the first call to send
        if (not _active)
        {
            _device->activateStream(_stream);
            _active = true;
        }

        size_t total = 0;
        const long long timeNs(md.time_spec.to_ticks(1e9));

        //a zero-length send with end of burst terminates the burst
        if (nsamps_per_buff == 0 and md.end_of_burst)
        {
            this->send_end_of_burst(md, timeNs, timeout);
        }

        while (total < nsamps_per_buff)
        {
            int flags = 0;
            size_t numElems = (nsamps_per_buff-total);
            if (md.has_time_spec and total == 0) flags |= SOAPY_SDR_HAS_TIME;
            if (md.end_of_burst) flags |= SOAPY_SDR_END_BURST;
            for (size_t i = 0; i < _nchan; i++) _offsetBuffs[i] = ((char *)buffs[i]) + total*_elemSize;
            int ret = _device->writeStream(_stream, &(_offsetBuffs[0]), numElems, flags, timeNs, long(timeout*1e6));
            if (ret == SOAPY_SDR_TIMEOUT) break;
            if (ret < 0) throw std::runtime_error("UHDSoapyTxStream::send() = " + std::to_string(ret));
            total += ret;
        }

        //implement deactivation hook for very last sample consumed on end of burst
        if (_active and md.end_of_burst and total == nsamps_per_buff)
        {
            _device->deactivateStream(_stream);
            _active = false;
        }

        return total;
    }

    void send_end_of_burst(const uhd::tx_metadata_t &md, const long long timeNs, const double timeout)
    {
        int flags = SOAPY_SDR_END_BURST;
        if (md.has_time_spec) flags |= SOAPY_SDR_HAS_TIME;
        std::fill(_offsetBuffs.begin(), _offsetBuffs.end(), nullptr);
        int ret = _device->writeStream(_stream, &(_offsetBuffs[0]), 0, flags, timeNs, long(timeout*1e6));
        if (ret < 0 and ret != SOAPY_SDR_TIMEOUT)
        {
            throw std::runtime_error("UHDSoapyTxStream::send() end of burst = " + std::to_string(ret));
        }
    }

    bool recv_async_msg(uhd::async_metadata_t &md, double timeout = 0.1) override
    {
        size_t chanMask = 0;
        int flags = 0;
        long long timeNs = 0;
        int ret = _device->readStreamStatus(_stream, chanMask, flags, timeNs, long(timeout*1e6));

        //no status from this driver: behave like a timeout so polling callers don't spin
        if (ret == SOAPY_SDR_NOT_SUPPORTED)
        {
            std::this_thread::sleep_for(std::chrono::duration<double>(timeout));
            return false;
        }
        if (ret == SOAPY_SDR_TIMEOUT) return false;

        //save the first channel found in the mask
        md.channel = 0;
        const size_t maskBits = std::numeric_limits<size_t>::digits;
        for (size_t i = 0; i < std::min(_nchan, maskBits); i++)
        {
            if ((chanMask & (size_t(1) << i)) == 0) continue;
            md.channel = i;
            break;
        }

        //convert the time
        md.has_time_spec = (flags & SOAPY_SDR_HAS_TIME) != 0;
        md.time_spec = uhd::time_spec_t::from_ticks(timeNs, 1e9);

        md.event_code = async_event_code(ret, flags);
        return true;
    }

    static uhd::async_metadata_t::event_code_t async_event_code(const int ret, const int flags)
    {
        switch (ret)
        {
        case SOAPY_SDR_UNDERFLOW: return uhd::async_metadata_t::EVENT_CODE_UNDERFLOW;
        case SOAPY_SDR_TIME_ERROR: return uhd::async_metadata_t::EVENT_CODE_TIME_ERROR;
        }
        //stream error, corruption, and any other failure
        if (ret < 0) return uhd::async_metadata_t::EVENT_CODE_SEQ_ERROR;
        if ((flags & SOAPY_SDR_END_BURST) != 0) return uhd::async_metadata_t::EVENT_CODE_BURST_ACK;
#if UHD_VERSION >= 4090000
        return uhd::async_metadata_t::EVENT_CODE_OK;
#else
        return uhd::async_metadata_t::EVENT_CODE_USER_PAYLOAD;
#endif
    }

    #if UHD_VERSION >= 4080000
    void post_output_action(
        const std::shared_ptr<uhd::rfnoc::action_info>&, const size_t) override
    {
        throw uhd::not_implemented_error("post_output_action is not implemented here!");
    }
    #endif

    #if UHD_VERSION >= 4110000
    uhd::device_addr_t get_stream_info(const size_t /*chan*/) const override
    {
        throw uhd::not_implemented_error("get_stream_info is not implemented here!");
    }
    #endif

private:
    bool _active;
    std::shared_ptr<SoapySDR::Device> _device;
    SoapySDR::Stream *_stream;
    const size_t _nchan;
    const size_t _elemSize;
    std::vector<const void *> _offsetBuffs;
};

uhd::tx_streamer::sptr UHDSoapyDevice::get_tx_stream(const uhd::stream_args_t &args)
{
    uhd::tx_streamer::sptr stream(new UHDSoapyTxStream(_device, args));
    for(const size_t ch : args.channels) _tx_streamers[ch] = stream;
    if (args.channels.empty()) _tx_streamers[0] = stream;
    return stream;
}

bool UHDSoapyDevice::recv_async_msg(uhd::async_metadata_t &md, double timeout)
{
    //the device-level call names no channel: use the live TX streamer on the lowest channel
    for (const auto &entry : _tx_streamers)
    {
        auto stream = entry.second.lock();
        if (stream) return stream->recv_async_msg(md, timeout);
    }
    return false;
}

/***********************************************************************
 * Soapy Logger handle forward to UHD
 **********************************************************************/
static void UHDSoapyLogger(const SoapySDR::LogLevel logLevel, const char *message)
{
    switch(logLevel)
    {
    case SOAPY_SDR_FATAL:
    case SOAPY_SDR_CRITICAL:  UHD_LOG_FATAL(SOAPY_UHD_LOG_COMPONENT, message); break;
    case SOAPY_SDR_ERROR:     UHD_LOG_ERROR(SOAPY_UHD_LOG_COMPONENT, message); break;
    case SOAPY_SDR_WARNING:   UHD_LOG_WARNING(SOAPY_UHD_LOG_COMPONENT, message); break;
    case SOAPY_SDR_NOTICE:
    case SOAPY_SDR_INFO:      UHD_LOG_INFO(SOAPY_UHD_LOG_COMPONENT, message); break;
    case SOAPY_SDR_DEBUG:     UHD_LOG_DEBUG(SOAPY_UHD_LOG_COMPONENT, message); break;
    case SOAPY_SDR_TRACE:     UHD_LOG_TRACE(SOAPY_UHD_LOG_COMPONENT, message); break;
    case SOAPY_SDR_SSI:       UHD_LOG_FASTPATH(message); break;
    }
}

/***********************************************************************
 * Registration
 **********************************************************************/
static uhd::device::sptr makeUHDSoapyDevice(const uhd::device_addr_t &device_addr)
{
    SoapySDR::registerLogHandler(&UHDSoapyLogger);
    return uhd::device::sptr(new UHDSoapyDevice(device_addr));
}

static uhd::device_addrs_t findUHDSoapyDevice(const uhd::device_addr_t &args_)
{
    //prevent going into the the SoapyUHDDevice
    SoapySDR::Kwargs args(dictToKwargs(args_));
    if (args.count(SOAPY_UHD_NO_DEEPER) != 0) return uhd::device_addrs_t();
    //when driver is specified and its not uhd, we can go deeper...
    if (args.count("driver") != 0 and args.at("driver") != "uhd"){}
    else args[SOAPY_UHD_NO_DEEPER] = ""; //otherwise no-deeper

    //type filter for soapy devices
    if (args.count("type") != 0 and args.at("type") != "soapy") return uhd::device_addrs_t();

    uhd::device_addrs_t result;
    for(SoapySDR::Kwargs found : SoapySDR::Device::enumerate(args))
    {
        found.erase(SOAPY_UHD_NO_DEEPER);
        result.push_back(kwargsToDict(found));
        result.back()["type"] = "soapy";
        if (found.count("serial") == 0)
        {
            auto serial = std::hash<std::string>()(SoapySDR::KwargsToString(found));
            result.back()["serial"] = std::to_string(serial);
        }
    }
    return result;
}

UHD_STATIC_BLOCK(registerUHDSoapyDevice)
{
    uhd::device::register_device(&findUHDSoapyDevice, &makeUHDSoapyDevice, uhd::device::USRP);
}
