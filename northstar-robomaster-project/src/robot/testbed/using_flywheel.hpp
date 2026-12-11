/**
 * Declares the flywheels: the subsystem, its run commands, and the remote mappings that drive them.
 *
 * Bound to the remote's switches only, no keyboard:
 *
 * - Left switch UP: everything off. This is the safe position.
 * - Left switch MID: flywheels spin at the adjustable launch speed.
 * - Left switch DOWN: flywheels keep spinning and the kicker runs, but only while the flywheels
 *   are within the `FlywheelOnGovernor` band of their requested speed.
 * - Right switch: each flick up raises the launch speed by one step, each flick down lowers it by
 *   one step; return to the middle between flicks. The speed stops at the minimum and maximum
 *   and is kept while the flywheels are off. Watch `flywheelAdjustableSpeedCommand.launchSpeed`
 *   in the debugger to see the selected speed.
 *
 * `flywheelRunCommand` (fixed speed, trimmed against referee feedback) is declared but not bound.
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
using namespace src::control::governor;
using namespace tap::control::governor;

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

// flywheel mappings: run while the left switch is in the middle or down (anywhere but up)
Trigger leftSwitchMidOrDownRunAdjustableFlywheel =
    (TriggerHelpers::switchState(drivers(), Remote::Switch::LEFT_SWITCH, Remote::SwitchState::MID) ||
     TriggerHelpers::switchState(drivers(), Remote::Switch::LEFT_SWITCH, Remote::SwitchState::DOWN))
        .whileTrue(&flywheelAdjustableSpeedCommand);

Trigger rightSwitchUpIncrementFlywheelSpeed =
    TriggerHelpers::switchState(drivers(), Remote::Switch::RIGHT_SWITCH, Remote::SwitchState::UP)
        .onTrue(&incrementFlywheelSpeedCommand);

Trigger rightSwitchDownDecrementFlywheelSpeed =
    TriggerHelpers::switchState(drivers(), Remote::Switch::RIGHT_SWITCH, Remote::SwitchState::DOWN)
        .onTrue(&decrementFlywheelSpeedCommand);

// kicker, gated on the flywheels being up to speed
static constexpr float KICKER_VELOCITY = 40.0f;  // radians/second at the output shaft

src::control::kicker::KickerSubsystem kicker(
    drivers(),
    src::control::kicker::KICKER_PID_CONFIG,
    src::control::kicker::KICKER_CONFIG);

src::control::kicker::ConstantVelocityKickerCommand runKicker(&kicker, KICKER_VELOCITY);

FlywheelOnGovernor flywheelOnGovernor(flywheel);

GovernorLimitedCommand<1> runKickerWhenFlywheelsOn({&kicker}, runKicker, {&flywheelOnGovernor});

Trigger leftSwitchDownRunKickerWhenFlywheelsOn =
    TriggerHelpers::switchState(drivers(), Remote::Switch::LEFT_SWITCH, Remote::SwitchState::DOWN)
        .whileTrue(&runKickerWhenFlywheelsOn);
#endif

#endif  // USING_FLYWHEEL_HPP_
