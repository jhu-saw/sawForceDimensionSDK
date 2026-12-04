// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2014-2023 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2014-07-17

#ifndef _mtsForceDimension_h
#define _mtsForceDimension_h

#include <cisstMultiTask/mtsTaskContinuous.h>

#include <sawForceDimensionSDK/sawForceDimensionSDKExport.h>  // always include last

class mtsForceDimensionDevice;

class CISST_EXPORT mtsForceDimension: public mtsTaskContinuous
{
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

 public:
    inline mtsForceDimension(const std::string & componentName):
        mtsTaskContinuous(componentName, 256) {
        Init();
    }

    inline mtsForceDimension(const mtsTaskContinuousConstructorArg & arg):
        mtsTaskContinuous(arg) {
        Init();
    }

    ~mtsForceDimension(void) {};

    void Configure(const std::string & filename = "");
    void GetDeviceNames(std::list<std::string> & result) const;
    void GetButtonNames(const std::string & deviceName,
                        std::list<std::string> & result) const;
    void Startup(void);
    void Run(void);
    void Cleanup(void);

    enum ControlModeType {UNDEFINED, SERVO_CP, SERVO_CF, MOVE_CP};

 protected:

    void Init(void);

    bool mConfigured;

    struct {
        int Major;
        int Minor;
        int Release;
        int Revision;
    } mSDKVersion;

    int mNumberOfDevices;

    typedef std::list<mtsForceDimensionDevice *> DevicesType;
    DevicesType mDevices;
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsForceDimension);

#endif  // _mtsForceDimension_h
