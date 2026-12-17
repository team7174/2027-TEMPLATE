#pragma once

// Starter 1: hold a button to spin a roller. Release it to cut power.
#include <algorithm>
#include <memory>

#include "chargerlib/core/ConnectionAlertMonitor.hpp"
#include "chargerlib/core/MotorIOSim.hpp"
#include "chargerlib/core/TunableNumber.hpp"
#include "chargerlib/mechanisms/RollerMechanism.hpp"
#include "chargerlib/vendors/ctre/TalonFXMotorIO.hpp"
// EDIT HERE: SPARK swap 1/2: replace the Talon include above with this one:
// #include "chargerlib/vendors/rev/SparkMotorIO.hpp"
#include "wpi/commands2/CommandPtr.hpp"
#include "wpi/commands2/SubsystemBase.hpp"
#include "wpi/framework/RobotBase.hpp"

namespace subsystems {
class ExampleIntakeSubsystem final : public wpi::cmd::SubsystemBase {
public:
    explicit ExampleIntakeSubsystem(chargerlib::BatterySimManager& battery) {
        using namespace wpi::units::literals;
        // EDIT HERE: match the CAN ID, bus, direction and motor turns per roller turn.
        constexpr int id = 31;
        chargerlib::MotorConfig config{};
        config.gearRatio = 4.0;
        config.inverted = false;

        // Speed is measured at the roller. Estimate the voltage needed for 1 turn/sec.
        // EDIT HERE: use NeoVortex() instead for a Vortex motor, even in simulation.
        const auto model = wpi::math::DCMotor::KrakenX60();
        config.velocity.kV = model.Voltage({}, config.gearRatio * 1_tps) / 1_tps;
        if (wpi::RobotBase::IsReal()) {
            // REAL: only the robot should try to talk to the motor controller.
            motor = std::make_unique<chargerlib::ctre::TalonFXMotorIO>(id, ::ctre::phoenix6::CANBus{"canivore"}, config);
            // EDIT HERE: SPARK swap 2/2: replace the line above (Flex on CAN S0):
            // motor = std::make_unique<chargerlib::rev::SparkFlexMotorIO>(wpi::CANPort::CAN_S0, id, config);
        } else {
            // SIM: the last argument registers live current. Robot updates the shared
            // battery once per loop; don't register this motor a second time!
            motor = std::make_unique<chargerlib::MotorIOSim>(model, 0.01_kg_sq_m, config, battery);
            sim = static_cast<chargerlib::MotorIOSim*>(motor.get());
        }
        // Both paths now speak the same language. ChargerLib logs speed and target
        // under this folder; 0.1 turns/sec is how close counts as on speed.
        roller = std::make_unique<chargerlib::RollerMechanism>(
            *motor, chargerlib::RollerConfig{"/Subsystems/Intake", 0.1_tps});
    }

    // WPILib calls this every loop, even when no button is pressed.
    void Periodic() override {
        roller->Periodic();
        alerts.Update("Intake motor disconnected", Inputs().connected);
    }

    void SimulationPeriodic() override {
        using namespace wpi::units::literals;
        if (sim) sim->Step(20_ms); // Advance the pretend motor by one robot loop.
    }

    // RunEnd reserves this subsystem and stops it on release OR interruption.
    // Read the knob every loop so practice changes take effect while spinning.
    wpi::cmd::CommandPtr IntakeCommand() {
        return RunEnd([this] {
            roller->SetVelocity(wpi::units::turns_per_second_t{std::clamp(speed.Get(), 0.0, 5.0)});
        }, [this] { roller->Stop(); });
    }

    wpi::cmd::CommandPtr StopCommand() {
        return RunOnce([this] { roller->Stop(); });
    }

    const chargerlib::MotorInputs& Inputs() const { return roller->GetInputs(); }

private:
    // EDIT HERE: start at 2 turns/sec. Enable live tuning only during practice.
    static constexpr bool tuningEnabled = false;
    chargerlib::TunableNumber speed{"Intake/TurnsPerSecond", 2.0, tuningEnabled};
    chargerlib::ConnectionAlertMonitor alerts;
    // Declare the owner first so it outlives the roller that borrows it.
    std::unique_ptr<chargerlib::MotorIO> motor;
    chargerlib::MotorIOSim* sim = nullptr; // Same motor, not a second one.
    std::unique_ptr<chargerlib::RollerMechanism> roller;
};
}  // namespace subsystems