// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "Robot.hpp"
#include "RobotSupport.hpp"

#include <optional>

#include "wpi/commands2/CommandScheduler.hpp"
#include "wpi/hardware/bus/CANPort.hpp"

Robot::Robot() : container{batterySim} {
    if (IsSimulation()) {
        driveLoad.emplace(batterySim.Register([this] {
            return robot::DriveSupplyCurrent(container.drivetrain.GetModules());
        }));
    }
    // Hardware power logging stays opt-in until the SystemCore wiring is known.
    telemetry.Start(IsSimulation() ? std::optional{wpi::CANPort::CAN_S0} : std::nullopt);
    telemetry.LogConsole(IsSimulation() ? "Team 7174: Desktop Sim started" : "Team 7174: SystemCore started");
}

void Robot::RobotPeriodic() {
    wpi::cmd::CommandScheduler::GetInstance().Run();
    telemetry.Update();
}

void Robot::SimulationPeriodic() {
    batterySim.Update();
}

void Robot::DisabledInit() {}

void Robot::DisabledPeriodic() {}

void Robot::DisabledExit() {}

void Robot::AutonomousInit() {
    autonomousCommand = container.GetAutonomousCommand();

    if (autonomousCommand) {
        wpi::cmd::CommandScheduler::GetInstance().Schedule(autonomousCommand);
    }
}

void Robot::AutonomousPeriodic() {}

void Robot::AutonomousExit() {}

void Robot::TeleopInit() {
    robot::CancelAuto(autonomousCommand, wpi::cmd::CommandScheduler::GetInstance());
}

void Robot::TeleopPeriodic() {}

void Robot::TeleopExit() {}

void Robot::UtilityInit() {
    wpi::cmd::CommandScheduler::GetInstance().CancelAll();
}

void Robot::UtilityPeriodic() {}

void Robot::UtilityExit() {}

#ifndef RUNNING_WPILIB_TESTS
int main() {
    return wpi::StartRobot<Robot>();
}
#endif
