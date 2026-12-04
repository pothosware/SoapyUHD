// Copyright (c) 2026 SoapyUHD contributors
// SPDX-License-Identifier: GPL-3.0
//
// Log forwarding between SoapySDR and UHD, with both modules loaded in one process:
// a message must keep its severity and must not bounce between the two loggers.

#include "SoapyUHDDevice.cpp"
#include "UHDSoapyDevice.cpp"
#include "FakeSoapyDevice.hpp"

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>

#if UHD_VERSION >= 4110000
using TestLoggingInfo = uhd::log::detail::logging_info;
#else
using TestLoggingInfo = uhd::log::logging_info;
#endif

struct ReceivedLog
{
    std::string message;
    uhd::log::severity_level verbosity;
};

static std::mutex receivedMutex;
static std::vector<ReceivedLog> received;

static void recordingLogger(const TestLoggingInfo &info)
{
    if (info.message.find("soapyuhd-test") == std::string::npos) return;
    std::lock_guard<std::mutex> lock(receivedMutex);
    received.push_back(ReceivedLog{info.message, info.verbosity});
}

static std::vector<ReceivedLog> receivedWithToken(const std::string &token)
{
    std::lock_guard<std::mutex> lock(receivedMutex);
    std::vector<ReceivedLog> out;
    for (const auto &log : received)
    {
        if (log.message.find(token) != std::string::npos) out.push_back(log);
    }
    return out;
}

static void waitForLogThread(void)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
}

static void test_message_is_delivered_once()
{
    SoapySDR::log(SOAPY_SDR_WARNING, "soapyuhd-test loop");
    waitForLogThread();
    const size_t first = receivedWithToken("loop").size();
    waitForLogThread();
    const size_t second = receivedWithToken("loop").size();
    std::cout << "loop message delivered " << first << " then " << second << " times\n";
    CHECK(first == 1);
    CHECK(second == first);
}

static void check_severity(const SoapySDR::LogLevel soapyLevel, const std::string &token,
    const uhd::log::severity_level expected)
{
    SoapySDR::log(soapyLevel, "soapyuhd-test " + token);
    waitForLogThread();
    const std::vector<ReceivedLog> logs = receivedWithToken(token);
    CHECK(not logs.empty());
    if (not logs.empty())
    {
        std::cout << token << " forwarded at UHD severity " << logs.front().verbosity << "\n";
        CHECK(logs.front().verbosity == expected);
    }
}

static void test_severity_is_preserved()
{
    check_severity(SOAPY_SDR_FATAL, "sev-fatal", uhd::log::fatal);
    check_severity(SOAPY_SDR_ERROR, "sev-error", uhd::log::error);
    check_severity(SOAPY_SDR_WARNING, "sev-warning", uhd::log::warning);
    check_severity(SOAPY_SDR_INFO, "sev-info", uhd::log::info);
    check_severity(SOAPY_SDR_DEBUG, "sev-debug", uhd::log::debug);
    check_severity(SOAPY_SDR_TRACE, "sev-trace", uhd::log::trace);
}

int main()
{
    uhd::log::set_log_level(uhd::log::trace);
    uhd::log::set_console_level(uhd::log::off);
    uhd::log::add_logger("test_recorder", &recordingLogger);

    //both modules in use: make_uhd() adds the UHD->SoapySDR logger and
    //makeUHDSoapyDevice() registers the SoapySDR->UHD log handler
    uhd::log::add_logger("SoapyUHDDevice", &SoapyUHDLogger);
    uhd::device::sptr dev = makeUHDSoapyDevice(fakeDeviceArgs());
    SoapySDR::setLogLevel(SOAPY_SDR_TRACE);

    test_message_is_delivered_once();
    test_severity_is_preserved();

    SoapySDR::registerLogHandler(nullptr);
    return finishTests();
}
