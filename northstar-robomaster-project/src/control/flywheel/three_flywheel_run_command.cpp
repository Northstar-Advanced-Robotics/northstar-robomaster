#include "three_flywheel_run_command.hpp"

namespace src::control::flywheel
{
ThreeFlywheelRunCommand::ThreeFlywheelRunCommand(
    ThreeFlywheelSubsystem *flywheel,
    float launchSpeed,
    tap::communication::serial::RefSerial *refSerial,
    float spin)
    : flywheel(flywheel),
      launchSpeed(launchSpeed),
      refSerial(refSerial),
      spin(spin)

{
    addSubsystemRequirement(flywheel);
}

void ThreeFlywheelRunCommand::initialize()
{
    flywheel->setDesiredSpin(spin);
    flywheel->setDesiredLaunchSpeed(launchSpeed);
}

void ThreeFlywheelRunCommand::execute()
{
    if (refSerial != nullptr)
    {
        float bulletSpeed = refSerial->getRobotData().turret.bulletSpeed;
        if (lastShotSpeed != bulletSpeed)
        {
            if (bulletSpeed > upperLimit)
            {
                launchSpeed -= decrement;
            }
            else if (bulletSpeed < lowerLimit)
            {
                launchSpeed += increment;
            }
        }
        lastShotSpeed = bulletSpeed;
    }
    flywheel->setDesiredLaunchSpeed(launchSpeed);
}

void ThreeFlywheelRunCommand::end(bool interrupted) { flywheel->setDesiredLaunchSpeed(0); }

}  // namespace src::control::flywheel
