#ifndef ELEVATOR_PRESET_COMMAND_HPP_
#define ELEVATOR_PRESET_COMMAND_HPP_

#include "tap/control/comprised_command.hpp"

#include "control/elevator/elevator_subsystem.hpp"

namespace src::control::elevator
{
class ElevatorPresetCommand : public tap::control::ComprisedCommand
{
public:
    ElevatorPresetCommand(tap::Drivers *drivers, ElevatorSubsystem *elevator, float targetPosition);
    void initialize() override;
    void execute() override;
    void end(bool interrupted) override;
    bool isFinished() override;

private:
    ElevatorSubsystem *elevator;
    float targetPosition;
};
}  // namespace src::control::elevator

#endif  // ELEVATOR_PRESET_COMMAND_HPP_