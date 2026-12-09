/**
 * Declares the flywheels: the subsystem, its run commands, and the remote mappings that drive them.
 *
 * - F toggles the flywheels at a fixed launch speed, trimmed against referee system feedback.
 * - G toggles the flywheels at an adjustable launch speed. Each time the right switch is flicked
 *   up the speed rises by one step, and each time it is flicked down it drops by one step; flick
 *   it back to the middle and out again to keep going. The speed stops at the minimum and maximum.
 *   Watch `flywheelAdjustableSpeedCommand.launchSpeed` in the debugger to see the selected speed.
 *
 * `testbed_control.cpp` includes this file unconditionally; the `#ifdef USING_FLYWHEEL` below is
 * what actually selects it, and that switch is set in `test_def.hpp`. Also define
 * `USING_TWO_FLYWHEEL` or `USING_SIX_FLYWHEEL` there to test two or six flywheels instead of
 * three.
 *
 * Everything is declared at file scope, which is why exactly one translation unit may include it.
 */
#ifdef USING_FLYWHEEL

#ifndef USING_FLYWHEEL_HPP_
#define USING_FLYWHEEL_HPP_

#include "robot/testbed/test_def.hpp"

using namespace tap::control;
using namespace src::control::flywheel;

#ifdef USING_TWO_FLYWHEEL
DJITwoFlywheelSubsystem flywheel(drivers(), LEFT_MOTOR_ID, RIGHT_MOTOR_ID, CAN_BUS);

// flywheel commands
TwoFlywheelRunCommand flywheelRunCommand(&flywheel, 15.0f, &drivers()->refSerial);
#elif defined(USING_SIX_FLYWHEEL)
DJISixFlywheelSubsystem flywheel(
    drivers(),
    LEFT_MOTOR_ID,
    RIGHT_MOTOR_ID,
    DOWN_MOTOR_ID,
    BACK_LEFT_MOTOR_ID,
    BACK_RIGHT_MOTOR_ID,
    BACK_DOWN_MOTOR_ID,
    CAN_BUS);

// flywheel commands
ThreeFlywheelRunCommand flywheelRunCommand(&flywheel, 15.0f, &drivers()->refSerial);
#else
DJIThreeFlywheelSubsystem flywheel(
    drivers(),
    LEFT_MOTOR_ID,
    RIGHT_MOTOR_ID,
    DOWN_MOTOR_ID,
    CAN_BUS);

// flywheel commands
ThreeFlywheelRunCommand flywheelRunCommand(&flywheel, 15.0f, &drivers()->refSerial);
#endif

// adjustable speed testing, launch speeds in meters/second
static constexpr float ADJUSTABLE_START_SPEED = 10.0f;
static constexpr float ADJUSTABLE_SPEED_STEP = 1.0f;
static constexpr float ADJUSTABLE_MIN_SPEED = 10.0f;
static constexpr float ADJUSTABLE_MAX_SPEED = 25.0f;

FlywheelAdjustableSpeedCommand flywheelAdjustableSpeedCommand(
    &flywheel,
    ADJUSTABLE_START_SPEED,
    ADJUSTABLE_SPEED_STEP,
    ADJUSTABLE_MIN_SPEED,
    ADJUSTABLE_MAX_SPEED);

ChangeFlywheelSpeedCommand incrementFlywheelSpeedCommand(
    &dummySubsystem,
    &flywheelAdjustableSpeedCommand,
    ChangeFlywheelSpeedCommand::Direction::INCREASE);

ChangeFlywheelSpeedCommand decrementFlywheelSpeedCommand(
    &dummySubsystem,
    &flywheelAdjustableSpeedCommand,
    ChangeFlywheelSpeedCommand::Direction::DECREASE);

// flywheel mappings
Trigger fPressedRunFlywheel =
    TriggerHelpers::button(drivers(), tap::communication::serial::Remote::Key::F)
        .toggleOnTrue(&flywheelRunCommand);

Trigger gPressedRunAdjustableFlywheel =
    TriggerHelpers::button(drivers(), tap::communication::serial::Remote::Key::G)
        .toggleOnTrue(&flywheelAdjustableSpeedCommand);

Trigger rightSwitchUpIncrementFlywheelSpeed =
    TriggerHelpers::switchState(drivers(), Remote::Switch::RIGHT_SWITCH, Remote::SwitchState::UP)
        .onTrue(&incrementFlywheelSpeedCommand);

Trigger rightSwitchDownDecrementFlywheelSpeed =
    TriggerHelpers::switchState(drivers(), Remote::Switch::RIGHT_SWITCH, Remote::SwitchState::DOWN)
        .onTrue(&decrementFlywheelSpeedCommand);
#endif

#endif  // USING_FLYWHEEL_HPP_
