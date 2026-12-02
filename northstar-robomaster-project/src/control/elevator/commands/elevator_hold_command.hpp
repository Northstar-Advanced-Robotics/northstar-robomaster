#ifndef ELEVATOR_HOLD_COMMAND_HPP_
#define ELEVATOR_HOLD_COMMAND_HPP_

#include "tap/control/comprised_command.hpp"

#include "control/elevator/elevator_subsystem.hpp"

namespace src::control::elevator
{
class ElevatorHoldCommand : public tap::control::ComprisedCommand
{
public:
    ElevatorHoldCommand(tap::Drivers *drivers, ElevatorSubsystem *elevator, float holdPosition);
    void initialize() override;
    void execute() override;
    void end(bool interrupted) override;
    bool isFinished() override;

private:
    ElevatorSubsystem *elevator;
    float holdPosition;
};
}  // namespace src::control::elevator

#endif  // ELEVATOR_HOLD_COMMAND_HPP_