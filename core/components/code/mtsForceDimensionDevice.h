// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2016-2025 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2016-11-10

#ifndef _mtsForceDimensionDevice_h
#define _mtsForceDimensionDevice_h

#include <future>
#include <sawForceDimensionSDK/mtsForceDimension.h>
#include <cisstMultiTask/mtsInterfaceProvided.h>
#include <cisstParameterTypes/prmBaseFrame.h>
#include <cisstParameterTypes/prmOperatingState.h>
#include <cisstParameterTypes/prmPositionCartesianGet.h>
#include <cisstParameterTypes/prmPositionCartesianSet.h>
#include <cisstParameterTypes/prmVelocityCartesianGet.h>
#include <cisstParameterTypes/prmForceCartesianGet.h>
#include <cisstParameterTypes/prmForceCartesianSet.h>
#include <cisstParameterTypes/prmForceTorqueJointSet.h>
#include <cisstParameterTypes/prmStateJoint.h>
#include <cisstParameterTypes/prmEventButton.h>

class mtsForceDimensionDevice
{
public:
    typedef std::list<mtsInterfaceProvided *> ButtonInterfaces;

    mtsForceDimensionDevice(const int deviceId,
                            const std::string & name,
                            const prmBaseFrame & baseFrame,
                            const bool forceInitialization,
                            mtsStateTable * stateTable,
                            mtsInterfaceProvided * interfaceProvided,
                            const ButtonInterfaces & buttonInterfaces);
    void Startup(void);
    void Run(void);
    void Cleanup(void);
    inline const std::string & Name(void) const {
        return m_name;
    }

    void GetButtonNames(std::list<std::string> & result) const;

protected:
    void GetRobotData(void);
    bool InitializeDevice(const bool force);
    void FinishInitialization(void);
    void InvalidateData(void);
    struct InitializationResult {
        std::string Error;
        bool Reused = false;
    };
    std::future<InitializationResult> m_initialization;
    bool m_disable_after_initialization = false;
    mtsForceDimension::ControlModeType m_mode_after_initialization = mtsForceDimension::SERVO_CP;
    bool m_gravity_after_initialization = true;
    bool InitializationError(const std::string & message);
    bool SetControlMode(const mtsForceDimension::ControlModeType & mode);

    // crtk state
    void state_command(const std::string & command);
    prmOperatingState m_operating_state;
    mtsFunctionWrite m_operating_state_event;

    void servo_cp(const prmPositionCartesianSet & newPosition);
    void body_servo_cf(const prmForceCartesianSet & newForce);
    void move_cp(const prmPositionCartesianSet & newPosition);
    void gripper_servo_jf(const prmForceTorqueJointSet & effortGripper);
    void use_gravity_compensation(const bool & gravityCompensation);
    void hold(void);
    void free(void);

    int m_device_id;
    std::string m_device_id_string;
    std::string m_name;
    prmBaseFrame m_base_frame;
    vctFrm3 m_base_transform;
    bool m_force_initialization;
    bool m_initialized;
    bool m_force_reinitialization = false;
    mtsStateTable * m_state_table;
    mtsInterfaceProvided * m_interface;

    uint mPreviousButtonMask;
    struct ButtonData {
        std::string Name;
        mtsFunctionWrite Function;
        bool Pressed;
    };
    typedef std::list<ButtonData *> ButtonsData;

    ButtonsData mButtonCallbacks;

    double m_gripper_direction;

    prmPositionCartesianGet m_local_measured_cp, m_measured_cp, m_setpoint_cp;
    prmVelocityCartesianGet m_local_measured_cv, m_measured_cv;
    prmForceCartesianGet m_body_measured_cf;

    prmStateJoint m_gripper_measured_js;
    vctMatRot3 m_orientation;

    mtsForceDimension::ControlModeType mControlMode;

    bool m_new_servo_cp;
    prmPositionCartesianSet m_servo_cp;
    prmForceCartesianSet m_body_servo_cf;
    double m_gripper_servo_jf;
    double m_gripper_servo_jp;
};

#endif
