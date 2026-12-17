#include "subsystems/ExampleIntakeSubsystem.hpp"
#include "subsystems/ExamplePivotSubsystem.hpp"
#include "subsystems/ExampleCustomSensorIO.hpp"
#include "subsystems/ExampleSuperstructureSubsystem.hpp"
#include "subsystems/ExampleVisionSubsystem.hpp"
#include "wpi/nt/BooleanTopic.hpp"
#include "wpi/nt/StringTopic.hpp"
#include "wpi/framework/RobotBase.hpp"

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

TEST_CASE("Examples: coordinated requests interlock, interrupt and forget disabled actions", "[examples]") {
    using Coordinator = subsystems::ExampleSuperstructureSubsystem;
    using Wanted = Coordinator::WantedState;
    using State = Coordinator::SystemState;
    Desktop desktop;
    PivotDisplay display;
    subsystems::ExampleIntakeSubsystem intake{desktop.battery};
    subsystems::ExamplePivotSubsystem pivot{desktop.battery};
    Coordinator coordinator{intake, pivot};
    auto reason = display.nt.GetStringTopic("/Subsystems/Superstructure/BlockingReason").Subscribe("");
    auto transition = display.nt.GetStringTopic("/Subsystems/Superstructure/SystemTransition").Subscribe("");
    auto tick = [&] {
        pivot.Periodic();
        coordinator.Periodic();
        intake.Periodic();
        pivot.SimulationPeriodic();
        intake.SimulationPeriodic();
        desktop.battery.Update();
    };
    auto score = coordinator.ScoreWhenReadyCommand();
    SECTION("startup before the first encoder sample") {
        score.get()->Initialize();
        coordinator.Periodic();
        intake.Periodic();
        CHECK(coordinator.State() == State::kPreparingToScore);
        CHECK(reason.Get() == "PivotNotCalibrated");
        CHECK(intake.State().mode == chargerlib::RollerMode::Disabled);
        score.get()->End(true);
        tick();
        CHECK(pivot.IsCalibrated());
        CHECK(coordinator.State() == State::kIdle);
    }
    SECTION("score only after reaching the requested angle") {
        tick();
        score.get()->Initialize();
        tick();
        REQUIRE(coordinator.State() == State::kPreparingToScore);
        for (int i = 0; i < 250 && !pivot.State().atGoal; ++i) {
            REQUIRE(coordinator.BlockingReason() == "WaitingForPivot");
            REQUIRE(intake.State().mode == chargerlib::RollerMode::Disabled);
            tick();
        }
        REQUIRE(pivot.State().atGoal);
        CHECK(coordinator.State() == State::kScoring);
        CHECK(transition.Get() == "PreparingToScore -> Scoring");
        CHECK(reason.Get() == "None");
        CHECK(intake.State().mode == chargerlib::RollerMode::Velocity);
        score.get()->End(true);
        CHECK(intake.State().mode == chargerlib::RollerMode::Disabled);
        CHECK(pivot.State().activeMode == chargerlib::ProfiledMode::Disabled);
    }
    SECTION("manual feed releases to idle") {
        auto feed = coordinator.RequestStateCommand(Wanted::kManualFeed);
        feed.get()->Initialize();
        tick();
        CHECK(coordinator.State() == State::kManualFeeding);
        CHECK(intake.State().mode == chargerlib::RollerMode::Velocity);
        CHECK(pivot.State().activeMode == chargerlib::ProfiledMode::Disabled);
        feed.get()->End(true);
        CHECK(coordinator.State() == State::kIdle);
        CHECK(intake.State().mode == chargerlib::RollerMode::Disabled);
    }
    SECTION("disable clears the request even before scheduler cancellation") {
        auto collect = coordinator.RequestStateCommand(Wanted::kIntake);
        collect.get()->Initialize();
        tick();
        tick();
        REQUIRE(coordinator.State() == State::kIntaking);
        REQUIRE(pivot.State().goalPosition == pivot.stowAngle);
        DS::SetEnabled(false);
        DS::NotifyNewData();
        tick();
        CHECK(coordinator.Wanted() == Wanted::kIdle);
        CHECK(coordinator.State() == State::kIdle);
        CHECK(reason.Get() == "Disabled");
        CHECK(intake.State().mode == chargerlib::RollerMode::Disabled);
        CHECK(pivot.State().activeMode == chargerlib::ProfiledMode::Disabled);
        DS::SetEnabled(true);
        DS::NotifyNewData();
        collect.get()->Execute();
        tick();
        CHECK(coordinator.Wanted() == Wanted::kIdle);
        CHECK(coordinator.State() == State::kIdle);
        CHECK(reason.Get() == "None");
        collect.get()->End(true);
    }
}

TEST_CASE("Examples: MegaTag2 seeds orientation, rejects bad frames and recovers", "[examples]") {
    using Vision = subsystems::ExampleVisionSubsystem;
    auto camera = std::make_unique<chargerlib::VisionIOSim>();
    auto* sim = camera.get();
    sim->SetConnected(true);
    chargerlib::MegaTag2Estimate frame{{2_m, 3_m, wpi::math::Rotation2d{30_deg}}, 9.9_s, 2, 2_m, 0.5};
    sim->SetMegaTag2(frame);
    Vision::Motion motion{{1_m, 1_m, wpi::math::Rotation2d{90_deg}}, 0.25_tps};
    int calls = 0;
    Vision vision{std::move(camera), [&] { return motion; }, [&](auto pose, auto time, auto noise) {
        ++calls;
        CHECK(pose == frame.pose);
        CHECK(time == frame.timestamp);
        CHECK(noise[0] == noise[1]);
        for (double sigma : noise) {
            CHECK(std::isfinite(sigma));
            CHECK(sigma > 0);
        }
    }, [] { return 10_s; }};
    auto nt = wpi::nt::NetworkTableInstance::GetDefault();
    auto reason = nt.GetStringTopic("/Subsystems/Vision/RejectionReason").Subscribe("");
    auto accepted = nt.GetBooleanTopic("/Subsystems/Vision/Accepted").Subscribe(false);
    auto connected = nt.GetBooleanTopic("/Subsystems/Vision/Connected").Subscribe(false);
    auto filtered = nt.GetStructTopic<wpi::math::Pose2d>("/Subsystems/Vision/FilteredPose").Subscribe({});
    vision.Periodic();
    REQUIRE(calls == 1);
    REQUIRE(sim->GetLastRobotOrientation());
    CHECK(sim->GetLastRobotOrientation()->yaw == 0.25_tr);
    CHECK(sim->GetLastRobotOrientation()->yawRate == motion.yawRate);
    CHECK(accepted.Get());
    CHECK(filtered.Get() == frame.pose);
    vision.Periodic();
    CHECK(reason.Get() == "DuplicateTimestamp");
    motion.yawRate = 3_tps;
    vision.Periodic();
    CHECK(reason.Get() == "ExcessiveYawRate");
    motion.yawRate = 0_tps;
    sim->SetMegaTag2({});
    vision.Periodic();
    CHECK(reason.Get() == "NoTags");
    frame.timestamp = 9.95_s;
    sim->SetMegaTag2(frame);
    sim->SetConnected(false);
    vision.Periodic();
    CHECK(vision.DisconnectAlert());
    CHECK_FALSE(connected.Get());
    CHECK_FALSE(accepted.Get());
    CHECK(reason.Get() == "Disconnected");
    REQUIRE(calls == 1);
    sim->SetConnected(true);
    vision.Periodic();
    CHECK_FALSE(vision.DisconnectAlert());
    CHECK(connected.Get());
    CHECK(reason.Get() == "None");
    CHECK(calls == 2);
}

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