#include "holonomic_chassis_subsystem.hpp"

#include <algorithm>
#include <cmath>

#include "tap/algorithms/math_user_utils.hpp"

using tap::algorithms::limitVal;

/*
    Chassis subsystem uses right hand rule, causing the following.
    +X: Forward
    +Y: Left
    +Rotation: CCW (headings, getChassisYaw, getChassisRotationSpeed, `rotational`)
*/

namespace src::control::chassis
{
HolonomicChassisSubsystem::HolonomicChassisSubsystem(
    tap::Drivers* drivers,
    const ChassisConfig& config,
    src::control::turret::TurretMotor* yawMotor,
    ChassisOdometry* chassisOdometry,
    src::communication::can::ChassisPowerSensor* powerSensor)
    : ChassisSubsystem(drivers, yawMotor, chassisOdometry),
      powerSensor(powerSensor),
      motors{
          Motor(drivers, config.leftFrontId, config.canBus, false, "LF", false, CHASSIS_GEAR_RATIO),
          Motor(drivers, config.leftBackId, config.canBus, false, "LB", false, CHASSIS_GEAR_RATIO),
          Motor(
              drivers,
              config.rightFrontId,
              config.canBus,
              false,
              "RF",
              false,
              CHASSIS_GEAR_RATIO),
          Motor(drivers, config.rightBackId, config.canBus, false, "RB", false, CHASSIS_GEAR_RATIO),
      }
{
    for (auto& pid : pidControllers)
    {
        pid.setParameter(config.wheelVelocityPidConfig);
    }
}

void HolonomicChassisSubsystem::initialize()
{
    for (auto& motor : motors)
    {
        motor.initialize();
    }
}

float HolonomicChassisSubsystem::getChassisRotationSpeed()
{
    float motorSum = 0.0f;
    for (const Motor& motor : motors)
    {
        motorSum += motor.getEncoder()->getVelocity();
    }

    return -(motorSum * WHEEL_DIAMETER_M / 2.0f) / (4 * DIST_TO_CENTER);
}

float HolonomicChassisSubsystem::calculateMaxRotationSpeed()
{
    float translationSpeed =
        (chassisOdometry != nullptr)
            ? chassisOdometry->getVelocityLocal().getLength()
            : sqrtf(
                  rampControllers[0].getValue() * rampControllers[0].getValue() +
                  rampControllers[1].getValue() * rampControllers[1].getValue());

    // While spinning, every wheel eventually carries the whole translation, so reserve all of it.
    float availableWheelSpeed = std::max(rpmToMps(MAX_M3508_RPM_CHASSIS) - translationSpeed, 0.0f);

    // While the power loop is limiting, shrink the spin limit with it, so beyblade gives up power
    // before translation does.
    return powerLimiter.getScale() * availableWheelSpeed / DIST_TO_CENTER;
}

void HolonomicChassisSubsystem::setVelocityTurretDrive(
    float forward,
    float sideways,
    float rotational)
{
    driveBasedOnHeading(forward, sideways, rotational, getTurretYaw());
}

void HolonomicChassisSubsystem::setVelocityFieldDrive(
    float forward,
    float sideways,
    float rotational)
{
    driveBasedOnHeading(forward, sideways, rotational, -getChassisYaw());
}

bool HolonomicChassisSubsystem::isPowerSensorOnline() const
{
    return powerSensor != nullptr && powerSensor->isOnline();
}

float HolonomicChassisSubsystem::getChassisPowerDraw()
{
    return isPowerSensorOnline() ? powerSensor->getPowerW() : 0.0f;
}

void HolonomicChassisSubsystem::resetDriveState()
{
    for (auto& ramp : rampControllers)
    {
        ramp.reset(0.0f);
    }
    desiredOutput.fill(0.0f);
    for (auto& pid : pidControllers)
    {
        pid.reset();
    }
    powerLimiter.reset();
}

void HolonomicChassisSubsystem::refreshSafeDisconnect()
{
    resetDriveState();
    // Taproot does not zero the motors itself: each keeps sending its last output until told
    // otherwise.
    for (auto& motor : motors)
    {
        motor.setDesiredOutput(0);
    }
}

void HolonomicChassisSubsystem::applyAccelerationToRamp(
    tap::algorithms::Ramp& ramp,
    float maxAcceleration,
    float maxDeceleration)
{
    bool accelerating =
        ramp.getTarget() * ramp.getValue() >= 0.0f && abs(ramp.getTarget()) > abs(ramp.getValue());
    ramp.update((accelerating ? maxAcceleration : maxDeceleration) * tap::Drivers::DT / 1E3F);
}

void HolonomicChassisSubsystem::driveBasedOnHeading(
    float forward,
    float sideways,
    float rotational,
    float heading)
{
    // In case we die or chassis powers off mid match we reset all this
    if (!motors[0].isMotorOnline() && !motors[1].isMotorOnline() && !motors[2].isMotorOnline() &&
        !motors[3].isMotorOnline())
    {
        resetDriveState();
        return;
    }

    rampControllers[0].setTarget(forward);
    applyAccelerationToRamp(rampControllers[0], CHASSIS_ACCEL_VALUE, CHASSIS_DECCEL_VALUE);

    rampControllers[1].setTarget(sideways);
    applyAccelerationToRamp(rampControllers[1], CHASSIS_ACCEL_VALUE, CHASSIS_DECCEL_VALUE);

    rampControllers[2].setTarget(rotational);
    applyAccelerationToRamp(rampControllers[2], ROTATION_ACCEL_VALUE, ROTATION_ACCEL_VALUE);

    float rampedXVelocity = rampControllers[0].getValue();
    float rampedYVelocity = rampControllers[1].getValue();
    float rampedRotational = rampControllers[2].getValue();

    float cosTheta = cos(heading);
    float sinTheta = sin(heading);
    float xVelLocal = rampedXVelocity * cosTheta - rampedYVelocity * sinTheta;
    float yVelLocal = rampedXVelocity * sinTheta + rampedYVelocity * cosTheta;

    setPeeking(abs(yVelLocal) > 0.1, yVelLocal > 0);

    std::array<float, NUM_MOTORS> translationSpeeds;
    translationSpeeds[static_cast<int>(MotorId::LF)] = mpsToRpm((xVelLocal - yVelLocal) / M_SQRT2);
    translationSpeeds[static_cast<int>(MotorId::RF)] = mpsToRpm((-xVelLocal - yVelLocal) / M_SQRT2);
    translationSpeeds[static_cast<int>(MotorId::RB)] = mpsToRpm((-xVelLocal + yVelLocal) / M_SQRT2);
    translationSpeeds[static_cast<int>(MotorId::LB)] = mpsToRpm((xVelLocal + yVelLocal) / M_SQRT2);

    // If translation alone asks a wheel for more than the motor can do, slow it on all four wheels
    // together so the direction of motion is kept.
    float fastestWheel = 0.0f;
    for (float speed : translationSpeeds)
    {
        fastestWheel = std::max(fastestWheel, abs(speed));
    }
    float translationScale =
        fastestWheel > MAX_M3508_RPM_CHASSIS ? MAX_M3508_RPM_CHASSIS / fastestWheel : 1.0f;

    // Translation has priority: rotation only gets the wheel speed translation leaves over.
    // Positive wheel output pivots the chassis CW, so negate to make `rotational` CCW positive.
    // Wheel speed from rotation is w*R, R = DIST_TO_CENTER (center to wheel).
    float rotationHeadroom =
        std::max(MAX_M3508_RPM_CHASSIS - fastestWheel * translationScale, 0.0f);
    float rotationalComponent = limitVal<float>(
        mpsToRpm(-rampedRotational * DIST_TO_CENTER),
        -rotationHeadroom,
        rotationHeadroom);

    for (size_t i = 0; i < NUM_MOTORS; i++)
    {
        desiredOutput[i] = translationSpeeds[i] * translationScale + rotationalComponent;
    }
}

// Debugger watch variables. Left non-static so the optimizer keeps them.
// modm::Vector2f debugGlobalPose;
// modm::Vector2f debugGlobalvelocity;
// modm::Vector2f debugLocalvelocity;
// float debugPowerLimitScale;
// float debugMeasuredPowerW;
// float debugPowerTargetW;
// bool debugPowerSensorOnline;

void HolonomicChassisSubsystem::refresh()
{
    for (size_t i = 0; i < NUM_MOTORS; i++)
    {
        pidControllers[i].update(
            desiredOutput[i] -
            motors[i].getEncoder()->getVelocity() * 60.0f / M_TWOPI / CHASSIS_GEAR_RATIO);
    }

    // Power loop: scale every output together so the measured draw meets the target. Positive
    // power flows from the PM01 chassis port into the chassis.
    bool sensorOnline = isPowerSensorOnline();
    float measuredPowerW = getChassisPowerDraw();
    float targetW = getChassisPowerTarget(drivers);
    float scale =
        powerLimiter.update(sensorOnline, measuredPowerW, targetW, getNoSensorScale(drivers));
    for (size_t i = 0; i < NUM_MOTORS; i++)
    {
        motors[i].setDesiredOutput(pidControllers[i].getValue() * scale);
    }

    // debugPowerLimitScale = scale;
    // debugMeasuredPowerW = measuredPowerW;
    // debugPowerTargetW = targetW;
    // debugPowerSensorOnline = sensorOnline;

    if (chassisOdometry != nullptr)
    {
        chassisOdometry->updateOdometry(
            motors[static_cast<int>(MotorId::LF)].getEncoder()->getVelocity(),
            motors[static_cast<int>(MotorId::LB)].getEncoder()->getVelocity(),
            motors[static_cast<int>(MotorId::RF)].getEncoder()->getVelocity(),
            motors[static_cast<int>(MotorId::RB)].getEncoder()->getVelocity());

        // debugGlobalPose = chassisOdometry->getPositionGlobal();
        // debugGlobalvelocity = chassisOdometry->getVelocityGlobal();
        // debugLocalvelocity = chassisOdometry->getVelocityLocal();
    }
}
}  // namespace src::control::chassis
