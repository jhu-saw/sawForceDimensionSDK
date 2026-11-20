/*
  (C) Copyright 2026 Johns Hopkins University (JHU), All Rights Reserved.

--- begin cisst license - do not edit ---

This software is provided "as is" under an open source license, with
no warranty.  The complete license can be found in license.txt and
http://www.cisst.org/cisst/license.txt.

--- end cisst license ---
*/

#include <dhdc.h>
#include <drdc.h>
#include <cisstCommon/cmnCommandLineOptions.h>

#include <chrono>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

static int Error(const std::string & operation)
{
    std::cerr << operation << ": " << dhdErrorGetLastStr() << std::endl;
    return 1;
}

static bool Status(const char id, const char * label)
{
    int status[DHD_MAX_STATUS] = {};
    if (dhdGetStatus(status, id) < 0) {
        Error("dhdGetStatus");
        return false;
    }
    std::cout << label
              << " initialized=" << drdIsInitialized(id)
              << " running=" << drdIsRunning(id)
              << " power=" << status[DHD_STATUS_POWER]
              << " connected=" << status[DHD_STATUS_CONNECTED]
              << " reset=" << status[DHD_STATUS_RESET]
              << " wrist_init=" << status[DHD_STATUS_WRIST_INIT]
              << " force=" << status[DHD_STATUS_FORCE]
              << " brake=" << status[DHD_STATUS_BRAKE];
#ifdef DHD_STATUS_AXIS_CHECKED
    std::cout << " axis_checked=" << status[DHD_STATUS_AXIS_CHECKED];
#endif
    std::cout << " raw=[";
    for (int i = 0; i < DHD_MAX_STATUS; ++i) {
        std::cout << (i ? "," : "") << status[i];
    }
    std::cout << "]" << std::endl;
    return true;
}

static bool Timed(const char * name, int (*operation)(char), const char id)
{
    std::cout << "CALL " << name << " id=" << int(id) << std::endl;
    const auto start = std::chrono::steady_clock::now();
    const int result = operation(id);
    const double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start).count();
    std::cout << "RETURN " << name << " result=" << result
              << " seconds=" << std::fixed << std::setprecision(6) << elapsed << std::endl;
    if (result < 0) {
        Error(name);
        return false;
    }
    return true;
}

static int Probe(const int index, const std::string & action, const int repeat)
{
    const int id = drdOpenID(static_cast<char>(index));
    if (id < 0) return Error("drdOpenID index=" + std::to_string(index));

    unsigned short serial = 0;
    const bool hasSerial = dhdGetSerialNumber(&serial, id) == 0;
    const char * name = dhdGetSystemName(id);
    std::cout << "DEVICE index=" << index << " id=" << id
              << " serial=" << (hasSerial ? std::to_string(serial) : "unknown")
              << " name=" << (name ? name : "unknown")
              << " supported=" << drdIsSupported(id) << std::endl;

    bool ok = Status(id, "OPEN");
    if (action != "status" && ok) {
        if (!drdIsSupported(id)) {
            std::cerr << "Device does not support DRD initialization" << std::endl;
            ok = false;
        } else {
            for (int i = 0; i < repeat && ok; ++i) {
                std::cout << "TRIAL " << i + 1 << " action=" << action << std::endl;
                if (action == "auto" || action == "auto-check") {
                    ok = Timed("drdAutoInit", drdAutoInit, id);
                    if (!Status(id, "AFTER_AUTO")) ok = false;
                }
                if (ok && (action == "check" || action == "auto-check")) {
                    ok = Timed("drdCheckInit", drdCheckInit, id);
                    if (!Status(id, "AFTER_CHECK")) ok = false;
                }
            }
        }
        // End an active experiment in brake mode, including after SDK errors.
        if (drdStop(false, id) < 0) {
            Error("drdStop");
            ok = false;
        }
        if (!Status(id, "AFTER_STOP")) ok = false;
    }
    if (drdClose(id) < 0) {
        Error("drdClose");
        ok = false;
    }
    std::cout << "CLOSED index=" << index << " success=" << ok << std::endl;
    return ok ? 0 : 1;
}

static int Number(const std::string & value, const int minimum, const int maximum)
{
    size_t end = 0;
    const int result = std::stoi(value, &end);
    if (end != value.size() || result < minimum || result > maximum) {
        throw std::invalid_argument("out of range: " + value);
    }
    return result;
}

int main(int argc, char ** argv)
{
    std::cout << std::unitbuf;
    std::string action = "status", indexText, repeatText = "1";
    cmnCommandLineOptions options;
    options.AddOptionOneValue("a", "action", "status (default), check, auto, or auto-check; initialization can move the device", cmnCommandLineOptions::OPTIONAL_OPTION, &action);
    options.AddOptionOneValue("i", "device-index", "device index; required for initialization actions", cmnCommandLineOptions::OPTIONAL_OPTION, &indexText);
    options.AddOptionOneValue("r", "repeat", "number of calls in the same connection (default 1)", cmnCommandLineOptions::OPTIONAL_OPTION, &repeatText);
    options.AddOptionNoValue("h", "help", "show usage");
    std::string errorMessage;
    if (!options.Parse(argc, argv, errorMessage)) {
        std::cerr << errorMessage << std::endl;
        options.PrintUsage(std::cerr);
        return 2;
    }
    if (options.IsSet("help")) {
        options.PrintUsage(std::cout);
        return 0;
    }
    int index = -1, repeat = 1;
    try {
        if ((action != "status" && action != "check"
                         && action != "auto" && action != "auto-check")
            || (action != "status" && !options.IsSet("device-index"))) {
            throw std::invalid_argument("invalid arguments");
        }
        if (options.IsSet("device-index")) index = Number(indexText, 0, 127);
        repeat = Number(repeatText, 1, 100);
    } catch (const std::exception & error) {
        std::cerr << error.what() << '\n';
        options.PrintUsage(std::cerr);
        return 2;
    }
    std::cout << "SDK " << dhdGetSDKVersionStr() << std::endl;
    const int count = dhdGetDeviceCount();
    std::cout << "DEVICE_COUNT " << count << std::endl;
    if (count < 1) return Error("No devices available");
    if (index >= count) {
        std::cerr << "Device index is outside the enumerated range" << std::endl;
        return 2;
    }
    if (index >= 0) return Probe(index, action, repeat);
    int result = 0;
    for (int i = 0; i < count; ++i) {
        if (Probe(i, action, repeat) != 0) result = 1;
    }
    return result;
}
