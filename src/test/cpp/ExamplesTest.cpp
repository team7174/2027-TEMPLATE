#include "../../../examples/ExampleIntakeSubsystem.hpp"
#include "../../../examples/ExamplePivotSubsystem.hpp"
#include "../../../examples/ExampleCustomSensorIO.hpp"

#include <array>
#include <cmath>
#include <memory>
#include <catch2/catch_test_macros.hpp>
#include "wpi/backend/NetworkTablesTelemetryBackend.hpp"
#include "wpi/nt/DoubleTopic.hpp"
#include "wpi/simulation/DriverStationSim.hpp"
#include "wpi/simulation/RoboRioSim.hpp"
#include "wpi/telemetry/TelemetryRegistry.hpp"

namespace {
using namespace wpi::units::literals;
using DS = wpi::sim::DriverStationSim;
using Power = wpi::sim::RoboRioSim;

// Catch2 starts HAL but not RobotBase, so supply the normal drawing backend.
struct PivotDisplay {
    wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::GetDefault();
    PivotDisplay() {
        wpi::telemetry::TelemetryRegistry::RegisterBackend("/ExamplePivot",
            std::make_shared<wpi::backend::NetworkTablesTelemetryBackend>(nt, "/Telemetry"));
    }
    ~PivotDisplay() {
        wpi::telemetry::TelemetryRegistry::RegisterBackend("/ExamplePivot", nullptr);
    }
};

struct Desktop {
    bool attached = DS::GetDsAttached();
    bool enabled = DS::GetEnabled();
    wpi::units::volt_t supply = Power::GetVInVoltage();
    chargerlib::BatterySimManager battery;

    Desktop() {
        DS::SetDsAttached(true);
        DS::SetEnabled(true);
        DS::NotifyNewData();
        battery.Update();
    }
    ~Desktop() {
        DS::SetDsAttached(attached);
        DS::SetEnabled(enabled);
        DS::NotifyNewData();
        Power::SetVInVoltage(supply);
    }
    void Tick(wpi::cmd::Subsystem& subsystem) {
        subsystem.Periodic();
        subsystem.SimulationPeriodic();
        battery.Update();
    }
};
}  // namespace

TEST_CASE("Examples: intake spins and stops on release or stop command", "[examples]") {
    REQUIRE_FALSE(wpi::RobotBase::IsReal());
    Desktop desktop;
    subsystems::ExampleIntakeSubsystem intake{desktop.battery};
    desktop.Tick(intake);
    const auto idle = Power::GetVInVoltage();
    auto run = intake.IntakeCommand();
    run.get()->Initialize();
    bool loaded = false;
    for (int i = 0; i < 100; ++i) {
        run.get()->Execute();
        desktop.Tick(intake);
        loaded |= Power::GetVInVoltage() < idle;
    }
    CHECK(loaded);
    CHECK(intake.Inputs().velocity > 1_tps);
    SECTION("button released") { run.get()->End(true); }
    SECTION("explicit stop") {
        auto stop = intake.StopCommand();
        stop.get()->Initialize();
        stop.get()->End(false);
    }
    for (int i = 0; i < 100; ++i) desktop.Tick(intake);
    CHECK(intake.Inputs().appliedVoltage == 0_V);
    CHECK(std::abs(intake.Inputs().velocity.value()) < 0.01);
}

TEST_CASE("Examples: pivot clamps both ends and stows", "[examples]") {
    REQUIRE_FALSE(wpi::RobotBase::IsReal());
    Desktop desktop;
    PivotDisplay display;
    auto degrees = display.nt.GetDoubleTopic("/Telemetry/ExamplePivot/Hinge/Arm/angle").Subscribe(-1);
    subsystems::ExamplePivotSubsystem pivot{desktop.battery};
    desktop.Tick(pivot); // Calibrate from the simulated absolute encoder first.
    auto move = [&](wpi::cmd::CommandPtr command, wpi::units::turn_t expected) {
        command.get()->Initialize();
        for (int i = 0; i < 220; ++i) {
            command.get()->Execute();
            desktop.Tick(pivot);
            const auto& state = pivot.State();
            REQUIRE(state.goalPosition == expected);
            REQUIRE(state.measuredPosition >= 0_tr);
            REQUIRE(state.measuredPosition <= 0.25_tr);
            REQUIRE(state.setpointPosition >= 0_tr);
            REQUIRE(state.setpointPosition <= 0.25_tr);
        }
        CHECK(pivot.State().atGoal);
        CHECK(std::abs(degrees.Get() - pivot.State().measuredPosition.value() * 360.0) < 0.001);
        CHECK(std::abs((pivot.State().measuredPosition - expected).value()) < 0.005);
        command.get()->End(true);
        desktop.Tick(pivot);
        CHECK(pivot.State().activeMode == chargerlib::ProfiledMode::Disabled);
    };
    move(pivot.GoToAngleCommand(0.5_tr), 0.25_tr);
    move(pivot.StowCommand(), 0.02_tr);
    move(pivot.GoToAngleCommand(-0.1_tr), 0_tr);
}

TEST_CASE("Examples: custom sensor logs both switches as a typed snapshot", "[examples]") {
    REQUIRE_FALSE(wpi::RobotBase::IsReal());
    using Inputs = example_sensor::Inputs;
    using Codec = wpi::util::Struct<Inputs>;
    auto sub = wpi::nt::NetworkTableInstance::GetDefault()
        .GetStructTopic<Inputs>("/Subsystems/Gate/Inputs").Subscribe({});
    example_sensor::ExampleCustomSensorIO sensor;
    for (const auto expected : {Inputs{true, false}, Inputs{false, true}}) {
        sensor.SetSimInputs(expected);
        sensor.Periodic();
        std::array<std::uint8_t, Codec::GetSize()> bytes{};
        Codec::Pack(bytes, sensor.GetInputs());
        CHECK(bytes[0] == expected.entryBlocked);
        CHECK(bytes[1] == expected.exitBlocked);
        for (auto actual : {Codec::Unpack(bytes), sub.Get()}) {
            CHECK(actual.entryBlocked == expected.entryBlocked);
            CHECK(actual.exitBlocked == expected.exitBlocked);
        }
    }
}