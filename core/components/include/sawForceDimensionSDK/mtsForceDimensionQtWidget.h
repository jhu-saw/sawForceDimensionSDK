// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2014-2023 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2014-07-21

#ifndef _mtsForceDimensionQtWidget_h
#define _mtsForceDimensionQtWidget_h

#include <cisstCommon/cmnUnits.h>
#include <cisstVector/vctForwardDeclarationsQt.h>

#include <cisstMultiTask/mtsForwardDeclarationsQt.h>
#include <cisstMultiTask/mtsComponent.h>
#include <cisstMultiTask/mtsIntervalStatistics.h>

#include <cisstParameterTypes/prmForwardDeclarationsQt.h>
#include <cisstParameterTypes/prmPositionCartesianGet.h>
#include <cisstParameterTypes/prmForceCartesianGet.h>
#include <cisstParameterTypes/prmStateJoint.h>

#include <QWidget>

// Always include last
#include <sawForceDimensionSDK/sawForceDimensionSDKQtExport.h>

class CISST_EXPORT mtsForceDimensionQtWidget : public QWidget, public mtsComponent
{
    Q_OBJECT;
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

 public:
    mtsForceDimensionQtWidget(const std::string & componentName, double periodInSeconds = 50.0 * cmn_ms);
    ~mtsForceDimensionQtWidget() {}

    void Configure(const std::string & filename = "");
    void Startup(void);
    void Cleanup(void);

 protected:
    virtual void closeEvent(QCloseEvent * event);

 private slots:
    void timerEvent(QTimerEvent * event);
    void SlotHome(void);
    void SlotHold(void);
    void SlotFree(void);

 private:
    //! setup GUI
    void setupUi(void);
    bool EnableIfNeeded(void);
    int TimerPeriodInMilliseconds;

 protected:

    mtsInterfaceRequired * m_device_interface;

    struct {
        mtsFunctionRead measured_cp;
        mtsFunctionRead body_measured_cf;
        mtsFunctionRead gripper_measured_js;
        mtsFunctionVoid hold;
        mtsFunctionVoid free;
        mtsFunctionRead period_statistics;
        mtsFunctionRead get_button_names;
        mtsFunctionRead operating_state;
    } Device;

 private:
    prmPositionCartesianGet m_measured_cp;
    prmForceCartesianGet m_body_measured_cf;
    prmStateJoint m_gripper_measured_js;

    prmPositionCartesianGetQtWidget * QPCGWidget;
    vctForceTorqueQtWidget * QFTWidget;
    prmStateJointQtWidget * QSJWidget;

    // timing
    mtsIntervalStatistics IntervalStatistics;
    mtsIntervalStatisticsQtWidget * QMIntervalStatistics;

    // messages
    mtsMessageQtWidget * QMMessage;

    // operating state
    prmOperatingStateQtWidget * QPOState;

    // buttons
    prmEventButtonQtWidgetComponent * QPBWidgetComponent;
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsForceDimensionQtWidget);

#endif // _mtsForceDimensionQtWidget_h
