#include "dji_six_flywheel_subsystem.hpp"

#include "tap/algorithms/math_user_utils.hpp"

using tap::algorithms::limitVal;

namespace src::control::flywheel
{
namespace
{
modm::Pid<float> makeFlywheelPid()
{
    return modm::Pid<float>(
        FLYWHEEL_PID_KP_DJI,
        FLYWHEEL_PID_KI_DJI,
        FLYWHEEL_PID_KD_DJI,
        FLYWHEEL_PID_MAX_ERROR_SUM_DJI,
        FLYWHEEL_PID_MAX_OUTPUT_DJI);
}
}  // namespace

DJISixFlywheelSubsystem::DJISixFlywheelSubsystem(
    tap::Drivers *drivers,
    tap::motor::MotorId frontLeftMotorId,
    tap::motor::MotorId frontRightMotorId,
    tap::motor::MotorId frontDownMotorId,
    tap::motor::MotorId backLeftMotorId,
    tap::motor::MotorId backRightMotorId,
    tap::motor::MotorId backDownMotorId,
    tap::can::CanBus canBus,
    std::array<bool, WHEEL_COUNT> inverted)
    : ThreeFlywheelSubsystem(drivers, SPIN_TO_INTERPOLATABLE_MPS_TO_RPM),
      velocityPids{
          makeFlywheelPid(),
          makeFlywheelPid(),
          makeFlywheelPid(),
          makeFlywheelPid(),
          makeFlywheelPid(),
          makeFlywheelPid()},
      rpmRamps{
          tap::algorithms::Ramp(0),
          tap::algorithms::Ramp(0),
          tap::algorithms::Ramp(0),
          tap::algorithms::Ramp(0),
          tap::algorithms::Ramp(0),
          tap::algorithms::Ramp(0)},
      motors{
          tap::motor::DjiMotor(
              drivers,
              frontLeftMotorId,
              canBus,
              inverted[FRONT_LEFT],
              "Front Left Flywheel"),
          tap::motor::DjiMotor(
              drivers,
              frontRightMotorId,
              canBus,
              inverted[FRONT_RIGHT],
              "Front Right Flywheel"),
          tap::motor::DjiMotor(
              drivers,
              frontDownMotorId,
              canBus,
              inverted[FRONT_DOWN],
              "Front Down Flywheel"),
          tap::motor::DjiMotor(
              drivers,
              backLeftMotorId,
              canBus,
              inverted[BACK_LEFT],
              "Back Left Flywheel"),
          tap::motor::DjiMotor(
              drivers,
              backRightMotorId,
              canBus,
              inverted[BACK_RIGHT],
              "Back Right Flywheel"),
          tap::motor::DjiMotor(
              drivers,
              backDownMotorId,
              canBus,
              inverted[BACK_DOWN],
              "Back Down Flywheel")}
{
}

void DJISixFlywheelSubsystem::initialize()
{
    for (auto &motor : motors)
    {
        motor.initialize();
    }
    prevTime = tap::arch::clock::getTimeMilliseconds();
}

void DJISixFlywheelSubsystem::setDesiredSpin(u_int16_t spin)
{
    if (auto spinSet = toSpinPreset(spin))
    {
        desiredSpin = spinSet.value();
        desiredSpinValue = spin;
    }
}

void DJISixFlywheelSubsystem::setDesiredLaunchSpeed(float speed)
{
    for (uint8_t i = 0; i < WHEEL_COUNT; i++)
    {
        float wheelSpeed = isDownWheel(i) ? speed * (desiredSpinValue / 100.0f) : speed;
        desiredLaunchSpeeds[i] = limitVal(wheelSpeed, 0.0f, MAX_DESIRED_LAUNCH_SPEED_RPM);
        rpmRamps[i].setTarget(launchSpeedToFlywheelRpm(desiredLaunchSpeeds[i]));
    }
}

void DJISixFlywheelSubsystem::setDesiredFlywheelSpeed(float rpm)
{
    for (uint8_t i = 0; i < WHEEL_COUNT; i++)
    {
        rpmRamps[i].setTarget(isDownWheel(i) ? rpm * (desiredSpinValue / 100.0f) : rpm);
    }
}

float DJISixFlywheelSubsystem::getDesiredLaunchSpeed() const
{
    float sum = 0;
    for (float speed : desiredLaunchSpeeds)
    {
        sum += speed;
    }
    return sum / WHEEL_COUNT;
}

float DJISixFlywheelSubsystem::getDesiredFlywheelSpeed() const
{
    float sum = 0;
    for (const auto &ramp : rpmRamps)
    {
        sum += ramp.getTarget();
    }
    return sum / WHEEL_COUNT;
}

float DJISixFlywheelSubsystem::getCurrentFlywheelAverageMotorRPM() const
{
    float sum = 0;
    for (uint8_t i = 0; i < WHEEL_COUNT; i++)
    {
        sum += getCurrentFlywheelMotorRPM(static_cast<Wheel>(i));
    }
    return sum / WHEEL_COUNT;
}

float DJISixFlywheelSubsystem::launchSpeedToFlywheelRpm(float launchSpeed) const
{
    modm::interpolation::Linear<modm::Pair<float, float>> mpsToRpmInterpolator = {
        spinToRPMMap.at(desiredSpin).data(),
        spinToRPMMap.at(desiredSpin).size()};
    return mpsToRpmInterpolator.interpolate(launchSpeed);
}

void DJISixFlywheelSubsystem::refresh()
{
    uint32_t currTime = tap::arch::clock::getTimeMilliseconds();
    if (currTime == prevTime)
    {
        return;
    }
    float rampStep = FRICTION_WHEEL_RAMP_SPEED * (currTime - prevTime);
    prevTime = currTime;

    for (uint8_t i = 0; i < WHEEL_COUNT; i++)
    {
        rpmRamps[i].update(rampStep);
        velocityPids[i].update(
            rpmRamps[i].getValue() - getCurrentFlywheelMotorRPM(static_cast<Wheel>(i)));
        motors[i].setDesiredOutput(static_cast<int32_t>(velocityPids[i].getValue()));
    }
}

void DJISixFlywheelSubsystem::refreshSafeDisconnect()
{
    for (auto &motor : motors)
    {
        motor.setDesiredOutput(0);
    }
}

}  // namespace src::control::flywheel
