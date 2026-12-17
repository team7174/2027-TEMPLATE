#pragma once

// Starter 2: a wrist that speeds up and slows down instead of jumping to a target.
#include <memory>

#include "chargerlib/core/ConnectionAlertMonitor.hpp"
#include "chargerlib/core/MotorIOSim.hpp"
#include "chargerlib/mechanisms/ProfiledPivotMechanism.hpp"
#include "chargerlib/vendors/ctre/CANcoderIO.hpp"
#include "chargerlib/vendors/ctre/TalonFXMotorIO.hpp"
#include "wpi/commands2/CommandPtr.hpp"
#include "wpi/commands2/SubsystemBase.hpp"
#include "wpi/framework/RobotBase.hpp"
#include "wpi/smartdashboard/Mechanism2d.hpp"
#include "wpi/smartdashboard/MechanismLigament2d.hpp"
#include "wpi/telemetry/Telemetry.hpp"

namespace subsystems {
class ExamplePivotSubsystem final : public wpi::cmd::SubsystemBase {
public:
    explicit ExamplePivotSubsystem(chargerlib::BatterySimManager& battery) {
        using namespace wpi::units::literals;
        // EDIT HERE: measure the safe range INSIDE the physical stops. One turn
        // is 360 degrees. Soft limits restrict requests, not momentum or gravity.
        chargerlib::PivotConfig limits{
            .telemetryRoot = "/Subsystems/Pivot",
            .minPosition = 0_tr,
            .maxPosition = 0.25_tr, // 90 degrees
            .constraints = {0.2_tps, 0.5_tr_per_s_sq}, // speed, then acceleration
            .positionTolerance = 0.005_tr,
            .absoluteZeroOffset = zeroReading};

        // EDIT HERE: motor turns per arm turn. Check that both sensors increase
        // when the arm goes up. Tune the position gain before using a loaded arm.
        chargerlib::MotorConfig config{};
        config.gearRatio = 20.0;
        config.inverted = false;
        config.position.kP = 10_V / 1_tr;
        if (wpi::RobotBase::IsReal()) {
            // REAL: the CANcoder on the arm tells us where we started at power-up.
            // EDIT HERE: actual bus name, Talon ID, then CANcoder ID.
            const ::ctre::phoenix6::CANBus bus{"canivore"};
            motor = std::make_unique<chargerlib::ctre::TalonFXMotorIO>(32, bus, config);
            encoder = std::make_unique<chargerlib::ctre::CANcoderIO>(33, bus);
        } else {
            // SIM: passing the shared battery automatically registers current.
            // This spinning shaft model does not simulate the arm's weight.
            motor = std::make_unique<chargerlib::MotorIOSim>(
                wpi::math::DCMotor::KrakenX60(), 0.02_kg_sq_m, config, battery);
            simMotor = static_cast<chargerlib::MotorIOSim*>(motor.get());
            encoder = std::make_unique<chargerlib::AbsoluteEncoderIOSim>();
            simEncoder = static_cast<chargerlib::AbsoluteEncoderIOSim*>(encoder.get());
            simEncoder->SetConnected(true);
            simEncoder->SetPosition(zeroReading); // Arm starts horizontal, not at raw zero.
        }

        // The root is the hinge. The pivot rotates the drawn line using the
        // measured angle, so a stalled arm doesn't look like it reached its goal.
        auto* arm = canvas.GetRoot("Hinge", 0.5, 0.5)->Append<wpi::MechanismLigament2d>("Arm", 1.0, 0_deg);
        pivot = std::make_unique<chargerlib::ProfiledPivotMechanism>(*motor, limits, encoder.get(), arm);
    }

    void Periodic() override {
        using namespace wpi::units::literals;
        pivot->Periodic(20_ms); // Reads both sensors and moves the target one step.
        alerts.Update("Pivot motor disconnected", pivot->GetInputs().connected);
        alerts.Update("Pivot angle not calibrated", pivot->IsCalibrated());
        wpi::telemetry::Log("ExamplePivot", canvas);
    }

    void SimulationPeriodic() override {
        using namespace wpi::units::literals;
        if (!simMotor) return;
        simMotor->Step(20_ms);
        // Both pretend sensors must see the same shaft, not the requested goal.
        chargerlib::MotorInputs shaft;
        simMotor->UpdateInputs(shaft);
        simEncoder->SetPosition(shaft.position + zeroReading);
        simEncoder->SetVelocity(shaft.velocity);
    }

    // Hold the button to move and hold position. Release cuts motor power!
    // Support a real arm before testing. A missing startup angle requires a
    // fresh button press after calibration; never replay an old goal.
    wpi::cmd::CommandPtr GoToAngleCommand(wpi::units::turn_t angle) {
        return StartEnd([this, angle] {
            if (pivot->IsCalibrated()) pivot->SetGoal(angle);
        }, [this] { pivot->Stop(); });
    }

    wpi::cmd::CommandPtr StowCommand() {
        return GoToAngleCommand(wpi::units::turn_t{0.02}); // EDIT HERE: parked angle
    }

    const chargerlib::PivotState& State() const { return pivot->GetState(); }

private:
    // EDIT HERE: CANcoder reading at mechanical zero, in turns. The pivot
    // subtracts this once; don't also subtract it in the CANcoder settings.
    static constexpr wpi::units::turn_t zeroReading{0.125};
    chargerlib::ConnectionAlertMonitor alerts;
    wpi::Mechanism2d canvas{2, 2};
    std::unique_ptr<chargerlib::MotorIO> motor;
    std::unique_ptr<chargerlib::AbsoluteEncoderIO> encoder;
    // These point into the owners above only in simulation.
    chargerlib::MotorIOSim* simMotor = nullptr;
    chargerlib::AbsoluteEncoderIOSim* simEncoder = nullptr;
    // Keep this last: it borrows the sensors, motor and drawing above.
    std::unique_ptr<chargerlib::ProfiledPivotMechanism> pivot;
};
}  // namespace subsystems