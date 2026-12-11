#ifndef FLYWHEEL_ADJUSTABLE_SPEED_COMMAND_HPP_
#define FLYWHEEL_ADJUSTABLE_SPEED_COMMAND_HPP_

#include "tap/control/command.hpp"
#include "tap/control/subsystem.hpp"

#include "control/flywheel/flywheel_interface.hpp"

namespace src::control::flywheel
{
/**
 * @ingroup flywheel
 *
 * Holds the flywheels at a launch speed that can be raised or lowered while the command is running.
 *
 * Meant for bench testing, where you want to step through launch speeds without reflashing. Call
 * `incrementSpeed` / `decrementSpeed` (usually through `ChangeFlywheelSpeedCommand`) to move the
 * speed by `step`, kept within `minSpeed` and `maxSpeed`. The selected speed is kept when the
 * command ends, so toggling the flywheels off and on resumes at the same speed. Spins the
 * flywheels down when it ends.
 */
class FlywheelAdjustableSpeedCommand : public tap::control::Command
{
public:
    /**
     * @param[in] flywheel The flywheel to drive, taken as a subsystem requirement.
     * @param[in] startSpeed The launch speed to start at, in meters/second.
     * @param[in] step How much each increment or decrement changes the launch speed, in
     *      meters/second.
     * @param[in] minSpeed The lowest launch speed that can be selected, in meters/second.
     * @param[in] maxSpeed The highest launch speed that can be selected, in meters/second.
     */
    FlywheelAdjustableSpeedCommand(
        FlywheelInterface *flywheel,
        float startSpeed,
        float step,
        float minSpeed,
        float maxSpeed);

    /// @return The name used to identify this command in logs and the scheduler.
    const char *getName() const override { return "Flywheel Adjustable Speed Command"; }

    /// Commands the flywheels to spin up to the current launch speed.
    void initialize() override;

    /// Re-commands the current launch speed, picking up any changes.
    void execute() override;

    /**
     * Commands the flywheels to zero, spinning them down.
     *
     * @param[in] interrupted Ignored; the flywheels are stopped either way.
     */
    void end(bool interrupted) override;

    /// @return Always `false`; this command runs until something else interrupts it.
    bool isFinished() const override { return false; }

    /// Raises the launch speed by `step`, stopping at `maxSpeed`.
    void incrementSpeed();

    /// Lowers the launch speed by `step`, stopping at `minSpeed`.
    void decrementSpeed();

    /// @return The currently selected launch speed, in meters/second.
    float getLaunchSpeed() const { return launchSpeed; }

private:
    /// The flywheel being driven.
    FlywheelInterface *flywheel;

    /// The launch speed currently selected, in meters/second.
    float launchSpeed;
    /// How much each increment or decrement changes the launch speed, in meters/second.
    float step;
    /// The lowest selectable launch speed, in meters/second.
    float minSpeed;
    /// The highest selectable launch speed, in meters/second.
    float maxSpeed;
};

/**
 * @ingroup flywheel
 *
 * Instant command that raises or lowers a `FlywheelAdjustableSpeedCommand`'s launch speed by one
 * step.
 *
 * Takes a requirement other than the flywheel (usually a dummy subsystem) so that scheduling it
 * does not interrupt the flywheel command it adjusts; the scheduler will not run a command with no
 * requirements at all.
 */
class ChangeFlywheelSpeedCommand : public tap::control::Command
{
public:
    /// Which way to move the launch speed.
    enum class Direction
    {
        INCREASE,
        DECREASE,
    };

    /**
     * @param[in] subsystem The subsystem to require. Must not be the flywheel.
     * @param[in] flywheelCommand The command whose launch speed is changed.
     * @param[in] direction Whether to raise or lower the launch speed.
     */
    ChangeFlywheelSpeedCommand(
        tap::control::Subsystem *subsystem,
        FlywheelAdjustableSpeedCommand *flywheelCommand,
        Direction direction)
        : flywheelCommand(flywheelCommand),
          direction(direction)
    {
        addSubsystemRequirement(subsystem);
    }

    /// @return The name used to identify this command in logs and the scheduler.
    const char *getName() const override { return "Change Flywheel Speed Command"; }

    /// Moves the launch speed by one step.
    void initialize() override
    {
        if (direction == Direction::INCREASE)
        {
            flywheelCommand->incrementSpeed();
        }
        else
        {
            flywheelCommand->decrementSpeed();
        }
    }

    /// Does nothing; all of the work happens in `initialize`.
    void execute() override {}

    /// Does nothing.
    void end([[maybe_unused]] bool interrupted) override {}

    /// @return Always `true`; this command completes in the iteration it is scheduled.
    bool isFinished() const override { return true; }

private:
    /// The command whose launch speed is changed.
    FlywheelAdjustableSpeedCommand *flywheelCommand;
    /// Whether this command raises or lowers the launch speed.
    Direction direction;
};
}  // namespace src::control::flywheel

#endif  // FLYWHEEL_ADJUSTABLE_SPEED_COMMAND_HPP_
