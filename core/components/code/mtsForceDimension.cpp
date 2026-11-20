/* -*- Mode: C++; tab-width: 4; indent-tabs-mode: nil; c-basic-offset: 4 -*-    */
/* ex: set filetype=cpp softtabstop=4 shiftwidth=4 tabstop=4 cindent expandtab: */

/*
  Author(s):  Anton Deguet
  Created on: 2016-11-10

  (C) Copyright 2016-2025 Johns Hopkins University (JHU), All Rights Reserved.

--- begin cisst license - do not edit ---

This software is provided "as is" under an open source license, with
no warranty.  The complete license can be found in license.txt and
http://www.cisst.org/cisst/license.txt.

--- end cisst license ---
*/

#include <cisstMultiTask/mtsInterfaceProvided.h>

#include <sawForceDimensionSDK/mtsForceDimension.h>

#include <cisstParameterTypes/prmOperatingState.h>
#include <cisstParameterTypes/prmPositionCartesianGet.h>
#include <cisstParameterTypes/prmPositionCartesianSet.h>
#include <cisstParameterTypes/prmVelocityCartesianGet.h>
#include <cisstParameterTypes/prmForceCartesianGet.h>
#include <cisstParameterTypes/prmForceCartesianSet.h>
#include <cisstParameterTypes/prmForceTorqueJointSet.h>
#include <cisstParameterTypes/prmStateJoint.h>
#include <cisstParameterTypes/prmEventButton.h>

#include "mtsForceDimensionDevice.h"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <json/json.h> // in order to read config file

#include <drdc.h>
#include <dhdc.h>

CMN_IMPLEMENT_SERVICES_DERIVED_ONEARG(mtsForceDimension, mtsTaskContinuous, mtsTaskContinuousConstructorArg);

mtsForceDimensionDevice::mtsForceDimensionDevice(const int deviceId,
                                                 const std::string & name,
                                                 const prmBaseFrame & baseFrame,
                                                 const bool forceInitialization,
                                                 mtsStateTable * stateTable,
                                                 mtsInterfaceProvided * interfaceProvided,
                                                 const mtsForceDimensionDevice::ButtonInterfaces & buttonInterfaces):
    m_device_id(deviceId),
    m_name(name),
    m_base_frame(baseFrame),
    m_force_initialization(forceInitialization),
    m_initialized(false),
    m_state_table(stateTable),
    m_interface(interfaceProvided)
{

    m_base_transform.From(m_base_frame.transform());
    mPreviousButtonMask = 0;

    // set gripper direction
    if (dhdIsLeftHanded(m_device_id)) {
        m_gripper_direction = -1.0;
    } else {
        m_gripper_direction = 1.0;
    }

    // get range for joints
    // this needs to be tested on actual device
#if 0
    vctDoubleVec jMin(DHD_MAX_DOF);
    vctDoubleVec jMax(DHD_MAX_DOF);
    int result = dhdGetJointAngleRange(jMin.Pointer(), jMax.Pointer(), m_device_id);
    std::cerr << "result: " << result << std::endl
              << jMin << std::endl
              << jMax << std::endl;

    std::cerr << "has wrist: " << dhdHasWrist(m_device_id) << std::endl;

    std::cerr << "has gripper: " << dhdHasGripper(m_device_id) << std::endl;

    std::cerr << "has active gripper: " << dhdHasActiveGripper(m_device_id) << std::endl;
#endif

    std::stringstream idString;
    idString << deviceId;
    m_device_id_string = idString.str();

    m_operating_state.IsBusy() = false;
    m_operating_state.Valid() = true;

    m_new_servo_cp = false;
    mControlMode = mtsForceDimension::UNDEFINED;

    m_body_servo_cf.Force().SetAll(0.0);
    m_gripper_servo_jf = 0.0;
    m_gripper_direction = 1.0;

    m_operating_state.State() = prmOperatingState::DISABLED;
    m_operating_state.IsHomed() = false;
    m_local_measured_cp.SetReferenceFrame(m_name + "_base");
    m_local_measured_cp.SetMovingFrame(m_name);
    m_local_measured_cv.SetReferenceFrame(m_name + "_base");
    m_local_measured_cv.SetMovingFrame(m_name);
    m_measured_cv.SetReferenceFrame(m_base_frame.reference_frame());
    m_measured_cv.SetMovingFrame(m_name);
    m_measured_cp.SetReferenceFrame(m_base_frame.reference_frame());
    m_measured_cp.SetMovingFrame(m_name);
    m_setpoint_cp.SetReferenceFrame(m_base_frame.reference_frame());
    m_setpoint_cp.SetMovingFrame(m_name);

    m_state_table->SetAutomaticAdvance(false);
    m_state_table->AddData(m_operating_state, "operating_state");
    m_state_table->AddData(m_base_frame, "base_frame");
    m_state_table->AddData(m_local_measured_cp, "local/measured_cp");
    m_state_table->AddData(m_local_measured_cv, "local/measured_cv");
    m_state_table->AddData(m_measured_cp, "measured_cp");
    m_state_table->AddData(m_measured_cv, "measured_cv");
    m_state_table->AddData(m_body_measured_cf, "body/measured_cf");
    m_state_table->AddData(m_setpoint_cp, "setpoint_cp");
    m_gripper_measured_js.Position().SetSize(1);
    m_gripper_measured_js.Velocity().SetSize(1);
    m_gripper_measured_js.Effort().SetSize(1);
    m_state_table->AddData(m_gripper_measured_js, "gripper/measured_js");

    if (m_interface) {
        // system messages
        m_interface->AddMessageEvents();
        // state
        m_interface->AddCommandReadState(*m_state_table, m_base_frame, "base_frame");
        m_interface->AddCommandReadState(*m_state_table, m_local_measured_cp, "local/measured_cp");
        m_interface->AddCommandReadState(*m_state_table, m_local_measured_cv, "local/measured_cv");
        m_interface->AddCommandReadState(*m_state_table, m_measured_cp,
                                         "measured_cp");
        m_interface->AddCommandReadState(*m_state_table, m_measured_cv,
                                         "measured_cv");
        m_interface->AddCommandReadState(*m_state_table, m_body_measured_cf,
                                         "body/measured_cf");
        m_interface->AddCommandReadState(*m_state_table, m_gripper_measured_js,
                                         "gripper/measured_js");
        m_interface->AddCommandReadState(*m_state_table, m_setpoint_cp,
                                         "setpoint_cp");
        // commands
        m_interface->AddCommandWrite(&mtsForceDimensionDevice::servo_cp,
                                     this, "servo_cp");
        m_interface->AddCommandWrite(&mtsForceDimensionDevice::body_servo_cf,
                                     this, "body/servo_cf");
        m_interface->AddCommandWrite(&mtsForceDimensionDevice::gripper_servo_jf,
                                     this, "gripper/servo_jf");
        m_interface->AddCommandWrite(&mtsForceDimensionDevice::move_cp,
                                     this, "move_cp");
        m_interface->AddCommandWrite(&mtsForceDimensionDevice::use_gravity_compensation,
                                     this, "use_gravity_compensation");
        m_interface->AddCommandVoid(&mtsForceDimensionDevice::hold,
                                    this, "hold");
        m_interface->AddCommandVoid(&mtsForceDimensionDevice::free,
                                    this, "free");
        // configuration
        m_interface->AddCommandRead(&mtsForceDimensionDevice::GetButtonNames,
                                    this, "get_button_names");
        // robot State
        m_interface->AddCommandWrite(&mtsForceDimensionDevice::state_command,
                                     this, "state_command", std::string(""));
        m_interface->AddCommandReadState(*m_state_table, m_operating_state,
                                         "operating_state");
        m_interface->AddEventWrite(m_operating_state_event, "operating_state",
                                   prmOperatingState());
        // stats
        m_interface->AddCommandReadState(*m_state_table, m_state_table->PeriodStats,
                                         "period_statistics");
    }

    // buttons
    const ButtonInterfaces::const_iterator endButtons = buttonInterfaces.end();
    ButtonInterfaces::const_iterator buttonInterface;
    for (buttonInterface = buttonInterfaces.begin();
         buttonInterface != endButtons;
         ++buttonInterface) {
        ButtonData * data = new ButtonData;
        mButtonCallbacks.push_back(data);
        data->Name = (*buttonInterface)->GetName();
        data->Pressed = false;
        (*buttonInterface)->AddEventWrite(data->Function, "Button", prmEventButton());
    }
}


void mtsForceDimensionDevice::InvalidateData(void)
{
    m_measured_cp.SetValid(false);
    m_local_measured_cp.SetValid(false);
    m_measured_cv.SetValid(false);
    m_local_measured_cv.SetValid(false);
    m_setpoint_cp.SetValid(false);
    m_body_measured_cf.SetValid(false);
    m_gripper_measured_js.SetValid(false);
}

bool mtsForceDimensionDevice::InitializationError(const std::string & message)
{
    // Called only by the component thread, after the SDK worker has finished.
    // A failed validation can leave the SDK initialized but unverified.
    m_force_reinitialization = true;
    m_initialized = false;
    mControlMode = mtsForceDimension::UNDEFINED;
    m_new_servo_cp = false;
    InvalidateData();
    drdStop(false, m_device_id);
    m_operating_state.IsHomed() = false;
    m_operating_state.IsBusy() = false;
    m_operating_state.SubState().clear();
    m_operating_state.State() = prmOperatingState::FAULT;
    m_operating_state_event(m_operating_state);
    m_interface->SendError(m_name + ": " + message + " [id:" + m_device_id_string + "]");
    return false;
}

bool mtsForceDimensionDevice::InitializeDevice(const bool force)
{
    if (m_initialization.valid()) {
        m_interface->SendWarning(m_name + ": initialization is already in progress");
        return false;
    }
    if (m_initialized && drdStop(false, m_device_id) < 0) {
        return InitializationError(std::string("failed to stop before initialization: ") + dhdErrorGetLastStr());
    }
    m_initialized = false;
    mControlMode = mtsForceDimension::UNDEFINED;
    m_new_servo_cp = false;
    m_body_servo_cf.Force().SetAll(0.0);
    m_gripper_servo_jf = 0.0;
    InvalidateData();
    m_disable_after_initialization = false;
    m_mode_after_initialization = mtsForceDimension::SERVO_CP;
    m_gravity_after_initialization = true;
    m_operating_state.IsHomed() = false;
    m_operating_state.IsBusy() = true;
    m_operating_state.SubState() = "HOMING";
    m_operating_state.State() = prmOperatingState::DISABLED;
    m_operating_state_event(m_operating_state);
    m_interface->SendStatus(m_name + ": checking initialization; device may move if homing is needed");

    // Homing must not block command processing in the component thread.
    // Each worker owns its device's SDK calls until its result is collected.
    // It never accesses cisst state, interfaces, or another device's SDK ID.
    const int id = m_device_id;
    const bool forceInitialization = force || m_force_reinitialization;
    try {
        m_initialization = std::async(std::launch::async, [id, forceInitialization]() {
            InitializationResult result;
            // AutoInit is sufficient for normal homing. On omega.7 with SDK
            // 3.17.7, repeated CheckInit calls sweep the endstops even while
            // initialized. Reserve that validation for forced recalibration.
            if (!drdIsSupported(id)) {
                result.Error = "device does not support DRD initialization";
            } else if (!forceInitialization && drdIsInitialized(id)) {
                result.Reused = true;
            } else if (drdAutoInit(id) < 0) {
                result.Error = std::string("failed to auto init: ") + dhdErrorGetLastStr();
            } else if (forceInitialization && drdCheckInit(id) < 0) {
                result.Error = std::string("failed to validate initialization: ") + dhdErrorGetLastStr();
            }
            // Brake while waiting for the component thread to accept the result.
            if (drdStop(false, id) < 0 && result.Error.empty()) {
                result.Error = std::string("failed to stop initialization: ") + dhdErrorGetLastStr();
            }
            return result;
        });
    } catch (const std::exception & error) {
        return InitializationError(std::string("failed to launch initialization: ") + error.what());
    }
    return true;
}

void mtsForceDimensionDevice::FinishInitialization(void)
{
    if (!m_initialization.valid()
        || m_initialization.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        return;
    }
    InitializationResult result;
    try {
        result = m_initialization.get();
    } catch (const std::exception & error) {
        InitializationError(std::string("initialization worker failed: ") + error.what());
        return;
    }
    if (!result.Error.empty()) {
        InitializationError(result.Error);
        return;
    }
    GetRobotData();
    if (!m_measured_cp.Valid()) {
        InitializationError(std::string("failed to read initialized pose: ") + dhdErrorGetLastStr());
        return;
    }
    m_initialized = true;
    m_force_reinitialization = false;
    m_operating_state.IsHomed() = true;
    m_operating_state.IsBusy() = false;
    m_operating_state.SubState().clear();
    if (!m_disable_after_initialization) {
        m_operating_state.State() = prmOperatingState::ENABLED;
        if (!SetControlMode(m_mode_after_initialization)) {
            return;
        }
        use_gravity_compensation(m_gravity_after_initialization);
    }
    m_operating_state_event(m_operating_state);
    m_interface->SendStatus(m_name + (result.Reused ? ": reusing existing initialization" : ": initialized"));
}

void mtsForceDimensionDevice::Startup(void)
{
    m_state_table->Start();
    m_initialized = false;
    m_force_reinitialization = m_force_initialization;
    m_operating_state.State() = prmOperatingState::DISABLED;
    m_operating_state.IsHomed() = false;
    m_operating_state.IsBusy() = false;
    InvalidateData();
    if (drdStop(false, m_device_id) < 0) {
        InitializationError(std::string("failed to disable device at startup: ") + dhdErrorGetLastStr());
    } else {
        // Controller initialization survives application restarts while powered.
        // Adopt it without moving the device or starting regulation.
        m_initialized = drdIsInitialized(m_device_id);
        m_operating_state.IsHomed() = m_initialized;
        m_operating_state_event(m_operating_state);
        m_interface->SendStatus(m_name + (m_initialized
            ? ": reusing existing initialization" : ": waiting for home command"));
    }
    m_state_table->Advance();
}

void mtsForceDimensionDevice::Run(void)
{
    m_state_table->Start();

    // Process commands even during homing; only the worker uses the SDK then.
    m_interface->ProcessMailBoxes();
    FinishInitialization();

    if (!m_initialized) {
        m_state_table->Advance();
        return;
    }

    // Read the initialized device even when disabled; control remains off.
    GetRobotData();
    if (!m_measured_cp.Valid()) {
        InitializationError(std::string("failed to read pose: ") + dhdErrorGetLastStr());
        m_state_table->Advance();
        return;
    }

    if (m_operating_state.State() != prmOperatingState::ENABLED) {
        m_state_table->Advance();
        return;
    }

    // control mode
    switch (mControlMode) {
    case mtsForceDimension::SERVO_CF: {
        // Wrenches are applied at the handle, so rotate without a moment arm.
        const vct3 force = m_base_transform.Rotation().Inverse()
            * vct3(m_body_servo_cf.Force()[0], m_body_servo_cf.Force()[1], m_body_servo_cf.Force()[2]);
        const vct3 torque = m_base_transform.Rotation().Inverse()
            * vct3(m_body_servo_cf.Force()[3], m_body_servo_cf.Force()[4], m_body_servo_cf.Force()[5]);
        dhdSetForceAndTorqueAndGripperForce(force[0], force[1], force[2],
                                            torque[0], torque[1], torque[2],
                                            m_gripper_direction * m_gripper_servo_jf,
                                            m_device_id);
        m_setpoint_cp.Position().Assign(m_measured_cp.Position());
        m_setpoint_cp.Valid() = m_measured_cp.Valid();
        break;
    }
    case mtsForceDimension::SERVO_CP:
        if (m_new_servo_cp) {
            const vct3 localGoal = m_base_transform.Inverse() * m_servo_cp.Goal().Translation();
            drdTrackPos(localGoal.X(),
                        localGoal.Y(),
                        localGoal.Z(),
                        m_device_id);
            m_new_servo_cp = false;
            m_setpoint_cp.Position().Assign(m_servo_cp.Goal());
            m_setpoint_cp.Valid() = true;
        }
        break;
    case mtsForceDimension::MOVE_CP:
        // check if the arm is still moving
        if (m_operating_state.IsBusy()
            && (!drdIsMoving(m_device_id))) {
            m_operating_state.IsBusy() = false;
            m_operating_state_event(m_operating_state);
            // save last setpoint using goal for move
            m_setpoint_cp.Position().Assign(m_servo_cp.Goal());
            m_setpoint_cp.Valid() = true;
        } else {
            // still moving, we update the setpoint from measured,
            // maybe there's a method in SDK to retrieve last setpoint
            // but I couldn't find it
            m_setpoint_cp.Position().Assign(m_measured_cp.Position());
            m_setpoint_cp.Valid() = m_measured_cp.Valid();
        }
        break;
    default:
        break;
    }
    m_state_table->Advance();
}

void mtsForceDimensionDevice::Cleanup(void)
{
    // Never close a device while its initialization SDK call is in progress.
    if (m_initialization.valid()) {
        m_initialization.wait();
    }
    drdStop(false, m_device_id);
    drdClose(m_device_id);
}

void mtsForceDimensionDevice::GetButtonNames(std::list<std::string> & result) const
{
    result.clear();
    const ButtonsData::const_iterator end = mButtonCallbacks.end();
    ButtonsData::const_iterator button;
    for (button = mButtonCallbacks.begin();
         button != end;
         ++button) {
        result.push_back((*button)->Name);
    }
}

void mtsForceDimensionDevice::GetRobotData(void)
{
    double rotation[3][3] = {};
    const bool positionValid = dhdGetPositionAndOrientationFrame(
        &m_local_measured_cp.Position().Translation().X(),
        &m_local_measured_cp.Position().Translation().Y(),
        &m_local_measured_cp.Position().Translation().Z(), rotation, m_device_id) >= 0;
    if (positionValid) {
        m_orientation.Row(0).Assign(rotation[0]);
        m_orientation.Row(1).Assign(rotation[1]);
        m_orientation.Row(2).Assign(rotation[2]);
        m_local_measured_cp.Position().Rotation() = m_orientation;
        m_measured_cp.Position() = m_base_transform * m_local_measured_cp.Position();
    }
    m_local_measured_cp.SetValid(positionValid);
    m_measured_cp.SetValid(positionValid);

    const bool linearValid = dhdGetLinearVelocity(
        &m_local_measured_cv.VelocityLinear().X(),
        &m_local_measured_cv.VelocityLinear().Y(),
        &m_local_measured_cv.VelocityLinear().Z(), m_device_id) >= 0;
    const bool angularValid = dhdGetAngularVelocityRad(
        &m_local_measured_cv.VelocityAngular().X(),
        &m_local_measured_cv.VelocityAngular().Y(),
        &m_local_measured_cv.VelocityAngular().Z(), m_device_id) >= 0;
    m_local_measured_cv.SetValid(linearValid && angularValid);
    if (m_local_measured_cv.Valid()) {
        m_measured_cv.SetVelocityLinear(m_base_transform.Rotation() * m_local_measured_cv.VelocityLinear());
        m_measured_cv.SetVelocityAngular(m_base_transform.Rotation() * m_local_measured_cv.VelocityAngular());
    }
    m_measured_cv.SetValid(m_local_measured_cv.Valid());

    double gripperEffort = 0.0;
    const bool forceValid = dhdGetForceAndTorqueAndGripperForce(
        &m_body_measured_cf.Force()[0], &m_body_measured_cf.Force()[1], &m_body_measured_cf.Force()[2],
        &m_body_measured_cf.Force()[3], &m_body_measured_cf.Force()[4], &m_body_measured_cf.Force()[5],
        &gripperEffort, m_device_id) >= 0;
    if (forceValid) {
        const vct3 force = m_base_transform.Rotation()
            * vct3(m_body_measured_cf.Force()[0], m_body_measured_cf.Force()[1], m_body_measured_cf.Force()[2]);
        const vct3 torque = m_base_transform.Rotation()
            * vct3(m_body_measured_cf.Force()[3], m_body_measured_cf.Force()[4], m_body_measured_cf.Force()[5]);
        for (size_t i = 0; i < 3; ++i) {
            m_body_measured_cf.Force()[i] = force[i];
            m_body_measured_cf.Force()[i + 3] = torque[i];
        }
    }
    m_body_measured_cf.SetValid(forceValid);

    const bool gripperPositionValid = dhdGetGripperAngleRad(&m_gripper_measured_js.Position().at(0), m_device_id) >= 0;
    if (gripperPositionValid) {
        m_gripper_measured_js.Position().at(0) *= m_gripper_direction;
    }
    double gripperVelocity = 0.0;
    const bool gripperVelocityValid = dhdGetGripperAngularVelocityRad(&gripperVelocity, m_device_id) >= 0;
    m_gripper_measured_js.Velocity().SetSize(gripperVelocityValid ? 1 : 0);
    if (gripperVelocityValid) {
        m_gripper_measured_js.Velocity().at(0) = m_gripper_direction * gripperVelocity;
    }
    m_gripper_measured_js.Effort().SetSize(forceValid ? 1 : 0);
    if (forceValid) {
        m_gripper_measured_js.Effort().at(0) = m_gripper_direction * gripperEffort;
    }
    m_gripper_measured_js.SetValid(gripperPositionValid);

    // buttons
    uint currentButtonMask = dhdGetButtonMask(m_device_id);
    // if any button pressed
    if (mPreviousButtonMask != currentButtonMask) {
        mPreviousButtonMask = currentButtonMask;
        uint index = 0;
        const ButtonsData::iterator buttonsEnd = mButtonCallbacks.end();
        ButtonsData::iterator button;
        for (button = mButtonCallbacks.begin();
             button != buttonsEnd;
             ++button) {
            const bool current =  (currentButtonMask & (1 << index));
            index++;
            if (current != (*button)->Pressed) {
                (*button)->Pressed = current;
                // generate event
                prmEventButton event;
                event.SetValid(true);
                if (current) {
                    event.SetType(prmEventButton::PRESSED);
                } else {
                    event.SetType(prmEventButton::RELEASED);
                }
                (*button)->Function(event);
            }
        }
    }
}

void mtsForceDimensionDevice::state_command(const std::string & command)
{
    if (m_initialization.valid()) {
        if (command == "home") {
            return;
        } else if (command == "disable") {
            m_disable_after_initialization = true;
        } else if (command == "enable") {
            m_disable_after_initialization = false;
        } else {
            m_interface->SendWarning(m_name + ": initialization is in progress; command ignored: " + command);
        }
        return;
    }
    if (command == "home") {
        // The dVRK console sends home after enabling, including after each
        // power-off/on cycle. Home must be idempotent for a calibrated device.
        if (m_initialized && !m_force_reinitialization && drdIsInitialized(m_device_id)) {
            m_interface->SendStatus(m_name + ": already homed; reusing initialization");
            m_operating_state_event(m_operating_state);
        } else {
            InitializeDevice(false);
        }
        return;
    }
    if (command == "unhome") {
        // Forget the wrapper's calibration only on an explicit request.
        // Defer SDK recalibration to home instead of resetting the controller.
        if (drdStop(false, m_device_id) < 0) {
            InitializationError(std::string("failed to stop before unhome: ") + dhdErrorGetLastStr());
            return;
        }
        m_initialized = false;
        m_force_reinitialization = true;
        mControlMode = mtsForceDimension::UNDEFINED;
        m_new_servo_cp = false;
        m_body_servo_cf.Force().SetAll(0.0);
        m_gripper_servo_jf = 0.0;
        InvalidateData();
        m_operating_state.IsHomed() = false;
        m_operating_state.IsBusy() = false;
        m_operating_state.State() = prmOperatingState::DISABLED;
        m_operating_state_event(m_operating_state);
        m_interface->SendStatus(m_name + ": unhomed; next home will initialize and validate");
        return;
    }
    if (command == "enable" && !m_initialized) {
        // CRTK clients normally enable before requesting home. Enabling here
        // changes only the logical state; control remains unavailable until homed.
        m_operating_state.State() = prmOperatingState::ENABLED;
        m_operating_state_event(m_operating_state);
        return;
    }
    std::string humanReadableMessage;
    prmOperatingState::StateType newOperatingState;
    try {
        if (m_operating_state.ValidCommand(prmOperatingState::CommandTypeFromString(command),
                                           newOperatingState, humanReadableMessage)) {
            if (command == "enable") {
                GetRobotData();
                if (!m_measured_cp.Valid()) {
                    InitializationError(std::string("failed to read pose before enable: ") + dhdErrorGetLastStr());
                    return;
                }
                m_operating_state.State() = prmOperatingState::ENABLED;
                if (!SetControlMode(mtsForceDimension::SERVO_CP)) {
                    return;
                }
            } else if (command == "disable") {
                drdStop(false, m_device_id);
                mControlMode = mtsForceDimension::UNDEFINED;
                m_operating_state.State() = prmOperatingState::DISABLED;
            } else {
                m_interface->SendStatus(this->m_name + ": state command \""
                                        + command + "\" is not supported yet");
            }
            // always emit event with current device state
            m_interface->SendStatus(this->m_name
                                    + ": current state is \""
                                    + prmOperatingState::StateTypeToString(m_operating_state.State()) + "\"");
            m_operating_state.Valid() = true;
            m_operating_state_event(m_operating_state);
        } else {
            m_interface->SendWarning(this->m_name + ": " + humanReadableMessage);
        }
    } catch (std::runtime_error & e) {
        m_interface->SendWarning(this->m_name + ": " + command + " doesn't seem to be a valid state_command (" + e.what() + ")");
    }
}

bool mtsForceDimensionDevice::SetControlMode(const mtsForceDimension::ControlModeType & mode)
{
    if (m_initialization.valid()) {
        // Preserve a Free/hold request made while homing. Motion targets and
        // applied forces are discarded until valid measurements are available.
        m_mode_after_initialization = mode == mtsForceDimension::SERVO_CF
            ? mtsForceDimension::SERVO_CF : mtsForceDimension::SERVO_CP;
        return false;
    }
    if (!m_initialized || m_operating_state.State() != prmOperatingState::ENABLED) {
        return false;
    }
    // return if we are already in this mode
    if (mode == mControlMode) {
        return true;
    }
    // transition to new mode
    switch (mode) {
    case mtsForceDimension::SERVO_CP:
    case mtsForceDimension::MOVE_CP:
        m_new_servo_cp = false;
        drdRegulatePos(true, m_device_id);
        drdRegulateRot(false, m_device_id);
        drdRegulateGrip(false, m_device_id);
        if (drdStart(m_device_id) < 0) {
            return InitializationError(std::string("failed to start control loop: ") + dhdErrorGetLastStr());
        }
        // start from current position
        m_servo_cp.Goal().Assign(m_measured_cp.Position());
        m_new_servo_cp = true;
        break;
    case mtsForceDimension::SERVO_CF:
        drdRegulatePos(false, m_device_id);
        drdStop(true, m_device_id);
        // start with 0 forces
        m_body_servo_cf.Force().SetAll(0.0);
        m_gripper_servo_jf = 0.0;
        break;
    default:
        break;
    }
    // assign mode
    mControlMode = mode;
    return true;
}

void mtsForceDimensionDevice::body_servo_cf(const prmForceCartesianSet & wrench)
{
    if (!SetControlMode(mtsForceDimension::SERVO_CF)) {
        return;
    }
    m_body_servo_cf = wrench;
}

void mtsForceDimensionDevice::gripper_servo_jf(const prmForceTorqueJointSet & effortGripper)
{
    if (effortGripper.ForceTorque().size() != 1) {
        m_interface->SendError(m_name + ": effort vector size for gripper servo_jf must be 1 [id:" + m_device_id_string + "]");
        return;
    }
    if (!SetControlMode(mtsForceDimension::SERVO_CF)) {
        return;
    }
    m_gripper_servo_jf = effortGripper.ForceTorque().at(0) * m_gripper_direction;
}

void mtsForceDimensionDevice::servo_cp(const prmPositionCartesianSet & position)
{
    if (!SetControlMode(mtsForceDimension::SERVO_CP)) {
        return;
    }
    m_servo_cp = position;
    m_new_servo_cp = true;
}

void mtsForceDimensionDevice::move_cp(const prmPositionCartesianSet & position)
{
    if (!SetControlMode(mtsForceDimension::MOVE_CP)) {
        return;
    }
    m_servo_cp = position;
    const vct3 localGoal = m_base_transform.Inverse() * m_servo_cp.Goal().Translation();
    drdMoveToPos(localGoal.X(),
                 localGoal.Y(),
                 localGoal.Z(),
                 false,
                 m_device_id);
    m_operating_state.IsBusy() = true;
    m_operating_state_event(m_operating_state);
}

/*
void mtsForceDimensionDevice::gripper_move_jp(const prmPositionCartesianSet & position)
{
drdMoveToGrip(m_gripper_servo_jp, false, m_device_id);
*/

void mtsForceDimensionDevice::hold(void)
{
    if (!SetControlMode(mtsForceDimension::SERVO_CP)) {
        return;
    }
    m_servo_cp.Goal().Assign(m_measured_cp.Position());
    dhdGetGripperGap(&m_gripper_servo_jp, m_device_id);
}

void mtsForceDimensionDevice::free(void)
{
    if (m_initialization.valid()) {
        m_gravity_after_initialization = true;
    }
    if (!SetControlMode(mtsForceDimension::SERVO_CF)) {
        return;
    }
    use_gravity_compensation(true);
}

void mtsForceDimensionDevice::use_gravity_compensation(const bool & gravity)
{
    if (m_initialization.valid()) {
        m_gravity_after_initialization = gravity;
        return;
    }
    if (gravity) {
        dhdSetGravityCompensation(DHD_ON, m_device_id);
    } else {
        dhdSetGravityCompensation(DHD_OFF, m_device_id);
    }
}

void mtsForceDimension::Init(void)
{
    mConfigured = false;
}

void mtsForceDimension::Configure(const std::string & filename)
{
    CMN_LOG_CLASS_INIT_VERBOSE << "Configure: using " << filename << std::endl;

    if (mConfigured) {
        CMN_LOG_CLASS_INIT_VERBOSE << "Configure: already configured" << std::endl;
        return;
    }

    typedef std::list<std::string> NoSerialDevicesType;
    NoSerialDevicesType noSerialDevices;
    typedef std::map<int, std::string> SerialDevicesType;
    SerialDevicesType serialDevices;
    std::map<std::string, prmBaseFrame> baseFrames;
    std::map<std::string, bool> forceInitialization;

    if (filename != "") {
        // read JSON file passed as param, see configAtracsysFusionTrack.json for an example
        std::ifstream jsonStream;
        jsonStream.open(filename.c_str());

        Json::Value jsonConfig, jsonValue;
        Json::Reader jsonReader;
        if (!jsonReader.parse(jsonStream, jsonConfig)) {
            CMN_LOG_CLASS_INIT_ERROR << "Configure: failed to parse configuration" << std::endl
                                     << jsonReader.getFormattedErrorMessages();
            return;
        }

        const Json::Value jsonDevices = jsonConfig["devices"];
        for (unsigned int index = 0; index < jsonDevices.size(); ++index) {
            jsonValue = jsonDevices[index];
            std::string deviceName = jsonValue["name"].asString();
            // make sure toolName is valid
            if (deviceName == "") {
                CMN_LOG_CLASS_INIT_ERROR << "Configure: invalid tool["
                                         << index << "] name found in "
                                         << filename << std::endl;
                return;
            }
            if (jsonValue["serial"].empty() || !jsonValue["serial"].isInt()) {
                CMN_LOG_CLASS_INIT_ERROR << "Configure: invalid tool["
                                         << index << "] serial found in "
                                         << filename << " (must be an integer)"
                                         << std::endl;
                return;
            }
            prmBaseFrame baseFrame;
            baseFrame.reference_frame() = deviceName + "_base";
            if (jsonValue.isMember("base_frame")) {
                const Json::Value & jsonBase = jsonValue["base_frame"];
                if (!jsonBase.isObject() || jsonBase.isMember("component") || jsonBase.isMember("interface")) {
                    throw std::runtime_error(deviceName + ": base_frame must be a fixed frame object");
                }
                if (jsonBase.isMember("reference_frame")) {
                    if (!jsonBase["reference_frame"].isString() || jsonBase["reference_frame"].asString().empty()) {
                        throw std::runtime_error(deviceName + ": base_frame.reference_frame must be a nonempty string");
                    }
                    baseFrame.reference_frame() = jsonBase["reference_frame"].asString();
                }
                if (jsonBase.isMember("transform")) {
                    const Json::Value & matrix = jsonBase["transform"];
                    if (!matrix.isArray() || matrix.size() != 4) {
                        throw std::runtime_error(deviceName + ": base_frame.transform must be a 4x4 matrix");
                    }
                    for (Json::ArrayIndex row = 0; row < 4; ++row) {
                        if (!matrix[row].isArray() || matrix[row].size() != 4) {
                            throw std::runtime_error(deviceName + ": base_frame.transform must be a 4x4 matrix");
                        }
                        for (Json::ArrayIndex col = 0; col < 4; ++col) {
                            if (!matrix[row][col].isNumeric() || !std::isfinite(matrix[row][col].asDouble())) {
                                throw std::runtime_error(deviceName + ": base_frame.transform entries must be finite numbers");
                            }
                            baseFrame.transform().Element(row, col) = matrix[row][col].asDouble();
                        }
                    }
                    const auto rotation = baseFrame.transform().Rotation();
                    vct3 cross;
                    cross.CrossProductOf(rotation.Column(0), rotation.Column(1));
                    if (!rotation.IsNormalized(1e-6)
                        || std::abs(vctDotProduct(cross, rotation.Column(2)) - 1.0) > 1e-6
                        || std::abs(matrix[3][0].asDouble()) > 1e-9
                        || std::abs(matrix[3][1].asDouble()) > 1e-9
                        || std::abs(matrix[3][2].asDouble()) > 1e-9
                        || std::abs(matrix[3][3].asDouble() - 1.0) > 1e-9) {
                        throw std::runtime_error(deviceName + ": base_frame.transform must be a proper rigid transform");
                    }
                }
            }
            if (jsonValue.isMember("force_initialization") && !jsonValue["force_initialization"].isBool()) {
                throw std::runtime_error(deviceName + ": force_initialization must be a boolean");
            }
            baseFrames[deviceName] = baseFrame;
            forceInitialization[deviceName] = jsonValue.get("force_initialization", false).asBool();
            int deviceSerial = jsonValue["serial"].asInt();
            if (deviceSerial == 0) {
                noSerialDevices.push_back(deviceName);
            } else {
                // check that this serial number hasn't already been assigned
                SerialDevicesType::const_iterator found = serialDevices.find(deviceSerial);
                if (found == serialDevices.end()) {
                    serialDevices[deviceSerial] = deviceName;
                } else {
                    CMN_LOG_CLASS_INIT_ERROR << "Configure: invalid tool["
                                             << index << "], serial number "
                                             << deviceSerial << " already used in "
                                             << filename << std::endl;
                    return;
                }
            }
        }
    }

    // required to change asynchronous operation mode
    dhdEnableExpertMode();

    // sdk version number
    dhdGetSDKVersion (&(mSDKVersion.Major),
                      &(mSDKVersion.Minor),
                      &(mSDKVersion.Release),
                      &(mSDKVersion.Revision));
    CMN_LOG_CLASS_INIT_VERBOSE << "Configure: using SDK "
                               << mSDKVersion.Major << "."
                               << mSDKVersion.Minor << "."
                               << mSDKVersion.Release << "."
                               << mSDKVersion.Revision << std::endl;

    mNumberOfDevices = dhdGetDeviceCount();
    if (mNumberOfDevices < 1) {
        CMN_LOG_CLASS_INIT_ERROR << "Configure: can't find any device.  Make sure you have the correct permissions to access the USB devices.  See also README.md for sawForceDimensionSDK" << std::endl;
        return;
    }

    // identify and name each device
    for (int i = 0;
         i < mNumberOfDevices; i++) {
        const int deviceId = drdOpenID(i);
        if (deviceId == -1) {
            CMN_LOG_CLASS_INIT_ERROR << "Configure: failed to open device "
                                     << i << ", id: " << deviceId << std::endl;
            continue;
        }
        std::string systemName = dhdGetSystemName(deviceId);
        bool hasSerial = true;
        ushort serialUShort = 0;
        if (dhdGetSerialNumber(&serialUShort, deviceId) != 0) {
            // error while getting serial number
            hasSerial = false;
            CMN_LOG_CLASS_INIT_WARNING << "Configure: can't retrieve serial number for device "
                                       << i << ", id: " << deviceId << std::endl;
        } else {
            CMN_LOG_CLASS_INIT_WARNING << "Configure: found device with serial number: " << serialUShort << std::endl;
        }
        // for some reason, FALCON serial number is always 65535
        if (dhdGetSystemType(deviceId) == DHD_DEVICE_FALCON) {
            hasSerial = false;
        }
        // find name of device based on serial number in configuration file
        std::string deviceName = "";
        if (hasSerial) {
            // look for name on map from configuration file
            SerialDevicesType::const_iterator found = serialDevices.find(serialUShort);
            if (found != serialDevices.end()) {
                deviceName = found->second;
            }
        }
        // if we still don't have a name
        if (deviceName == "") {
            // look in the list of names from configuration file
            if (!noSerialDevices.empty()) {
                deviceName = *(noSerialDevices.begin());
                noSerialDevices.pop_front();
            } else {
                // now we just make up a name
                std::stringstream tempName;
                tempName << systemName << std::setfill('0') << std::setw(2) << deviceId;
                deviceName = tempName.str();
            }
        }
        if (baseFrames.find(deviceName) == baseFrames.end()) {
            baseFrames[deviceName].reference_frame() = deviceName + "_base";
        }
        // create list of buttons based on device type
        std::list<mtsInterfaceProvided *> buttonInterfaces;
        if (dhdGetSystemType(deviceId) == DHD_DEVICE_FALCON) {
            buttonInterfaces.push_back(this->AddInterfaceProvided(deviceName + "/center"));
            buttonInterfaces.push_back(this->AddInterfaceProvided(deviceName + "/left"));
            buttonInterfaces.push_back(this->AddInterfaceProvided(deviceName + "/top"));
            buttonInterfaces.push_back(this->AddInterfaceProvided(deviceName + "/right"));
        }

        // create the device data and add to list of devices
        mtsStateTable * stateTable
            = new mtsStateTable(StateTable.GetHistoryLength(),
                                deviceName);
        mtsInterfaceProvided * interfaceProvided
            = this->AddInterfaceProvided(deviceName);
        if (!interfaceProvided) {
            CMN_LOG_CLASS_INIT_ERROR << "Configure: can't create interface provided with name \""
                                     << deviceName << "\".  Device "
                                     << i << ", id: " << deviceId << std::endl;
            return;
        }
        mtsForceDimensionDevice * device =
            new mtsForceDimensionDevice(deviceId, deviceName,
                                        baseFrames[deviceName], forceInitialization[deviceName],
                                        stateTable, interfaceProvided,
                                        buttonInterfaces);
        mDevices.push_back(device);
    }
    mConfigured = true;
}


void mtsForceDimension::Startup(void)
{
    const DevicesType::iterator end = mDevices.end();
    DevicesType::iterator device;
    for (device = mDevices.begin();
         device != end;
         ++device) {
        (*device)->Startup();
    }
}


void mtsForceDimension::GetDeviceNames(std::list<std::string> & result) const
{
    result.clear();
    const DevicesType::const_iterator end = mDevices.end();
    DevicesType::const_iterator device;
    for (device = mDevices.begin();
         device != end;
         ++device) {
        result.push_back((*device)->Name());
    }
}

void mtsForceDimension::GetButtonNames(const std::string & deviceName,
                                       std::list<std::string> & result) const
{
    result.clear();
    const DevicesType::const_iterator end = mDevices.end();
    DevicesType::const_iterator device;
    for (device = mDevices.begin();
         device != end;
         ++device) {
        if ((*device)->Name() == deviceName) {
            (*device)->GetButtonNames(result);
            return;
        }
    }
}

void mtsForceDimension::Run(void)
{
    // process mts commands using interface->ProcessMailBoxes
    // DO NOT USE ProcessQueuedCommands() !!!

    const DevicesType::iterator end = mDevices.end();
    DevicesType::iterator device;
    for (device = mDevices.begin();
         device != end;
         ++device) {
        (*device)->Run();
    }
}

void mtsForceDimension::Cleanup(void)
{
    const DevicesType::iterator end = mDevices.end();
    DevicesType::iterator device;
    for (device = mDevices.begin();
         device != end;
         ++device) {
        (*device)->Cleanup();
    }
}
