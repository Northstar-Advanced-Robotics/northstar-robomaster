#include "flywheel_adjustable_speed_command.hpp"

#include "tap/algorithms/math_user_utils.hpp"

using tap::algorithms::limitVal;

namespace src::control::flywheel
{
FlywheelAdjustableSpeedCommand::FlywheelAdjustableSpeedCommand(
    FlywheelInterface *flywheel,
    float startSpeed,
    float step,
    float minSpeed,
    float maxSpeed)
    : flywheel(flywheel),
      launchSpeed(limitVal(startSpeed, minSpeed, maxSpeed)),
      step(step),
      minSpeed(minSpeed),
      maxSpeed(maxSpeed)
{
    addSubsystemRequirement(flywheel);
}

void FlywheelAdjustableSpeedCommand::initialize() { flywheel->setDesiredLaunchSpeed(launchSpeed); }

void FlywheelAdjustableSpeedCommand::execute() { flywheel->setDesiredLaunchSpeed(launchSpeed); }

void FlywheelAdjustableSpeedCommand::end(bool interrupted) { flywheel->setDesiredLaunchSpeed(0); }

void FlywheelAdjustableSpeedCommand::incrementSpeed()
{
    launchSpeed = limitVal(launchSpeed + step, minSpeed, maxSpeed);
}

void FlywheelAdjustableSpeedCommand::decrementSpeed()
{
    launchSpeed = limitVal(launchSpeed - step, minSpeed, maxSpeed);
}

}  // namespace src::control::flywheel
