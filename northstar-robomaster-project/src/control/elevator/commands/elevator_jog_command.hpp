#ifndef ELEVATOR_JOG_COMMAND_HPP_
#define ELEVATOR_JOG_COMMAND_HPP_

#include "tap/control/comprised_command.hpp"

#include "control/elevator/elevator_subsystem.hpp"

namespace src::control::elevator
{
class ElevatorJogCommand : public tap::control::ComprisedCommand
{
public:
    ElevatorJogCommand(tap::Drivers *drivers, ElevatorSubsystem *elevator, float jogPosition);
    void initialize() override;
    void execute() override;
    void end(bool interrupted) override;
    bool isFinished() override;

private:
    ElevatorSubsystem *elevator;
    float jogPosition;
};
}  // namespace src::control::elevator

#endif  // ELEVATOR_JOG_COMMAND_HPP_