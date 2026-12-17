#include <concepts>
#include <limits>
#include <stdexcept>
#include <type_traits>

#include <catch2/catch_test_macros.hpp>

#include "chargerlib/vendors/ctre/PigeonGyroIO.hpp"
#include "chargerlib/vendors/ctre/TalonFXMotorIO.hpp"

using chargerlib::ctre::PigeonGyroIO;
using chargerlib::ctre::TalonFXMotorIO;
using ctre::phoenix6::CANBus;
using namespace wpi::units::literals;

static_assert(std::derived_from<TalonFXMotorIO, chargerlib::MotorIO>);
static_assert(std::derived_from<PigeonGyroIO, chargerlib::GyroIO>);
static_assert(std::constructible_from<TalonFXMotorIO, int, CANBus, chargerlib::MotorConfig>);
static_assert(std::constructible_from<PigeonGyroIO, int, CANBus>);
static_assert(!std::is_constructible_v<TalonFXMotorIO, int, chargerlib::MotorConfig>);
static_assert(!std::is_constructible_v<PigeonGyroIO, int>);

TEST_CASE("TalonFX maps typed gains and electrical configuration", "[chargerlib][ctre]") {
    using namespace ctre::phoenix6::signals;
    chargerlib::MotorConfig config{.gearRatio = 7.5, .inverted = true, .brakeMode = false,
        .supplyCurrentLimit = 30_A, .statorCurrentLimit = 65_A};
    auto setGains = [](auto& gains, double offset) {
        gains.kP = decltype(gains.kP){offset + 1};
        gains.kI = decltype(gains.kI){offset + 2};
        gains.kD = decltype(gains.kD){offset + 3};
        gains.kS = decltype(gains.kS){offset + 4};
        gains.kV = decltype(gains.kV){offset + 5};
        gains.kA = decltype(gains.kA){offset + 6};
    };
    setGains(config.position, 0);
    setGains(config.velocity, 10);
    const auto mapped = TalonFXMotorIO::BuildConfiguration(config);
    CHECK(mapped.Feedback.SensorToMechanismRatio.value() == 7.5);
    CHECK(mapped.MotorOutput.Inverted == InvertedValue::Clockwise_Positive);
    CHECK(mapped.MotorOutput.NeutralMode == NeutralModeValue::Coast);
    CHECK(mapped.CurrentLimits.SupplyCurrentLimit == 30_A);
    CHECK(mapped.CurrentLimits.StatorCurrentLimit == 65_A);
    CHECK(mapped.CurrentLimits.SupplyCurrentLimitEnable);
    CHECK(mapped.CurrentLimits.StatorCurrentLimitEnable);
    CHECK(mapped.CurrentLimits.SupplyCurrentLowerTime == 0_s);
    auto checkGains = [](const auto& slot, double offset) {
        CHECK(slot.kP.value() == offset + 1);
        CHECK(slot.kI.value() == offset + 2);
        CHECK(slot.kD.value() == offset + 3);
        CHECK(slot.kS.value() == offset + 4);
        CHECK(slot.kV.value() == offset + 5);
        CHECK(slot.kA.value() == offset + 6);
    };
    checkGains(mapped.Slot0, 0);
    checkGains(mapped.Slot1, 10);
    config.statorCurrentLimit = 801_A;
    CHECK_THROWS_AS(TalonFXMotorIO::BuildConfiguration(config), std::invalid_argument);
}

TEST_CASE("CTRE adapters instantiate on an explicit desktop simulation bus", "[chargerlib][ctre]") {
    const CANBus bus{"sim"};
    TalonFXMotorIO motor{54, bus, {}};
    PigeonGyroIO gyro{55, bus};
    chargerlib::MotorInputs motorInputs;
    chargerlib::GyroInputs gyroInputs;
    motor.UpdateInputs(motorInputs);
    gyro.UpdateInputs(gyroInputs);
    motor.Disable();
    CHECK_THROWS_AS(motor.SetVoltage(wpi::units::volt_t{std::numeric_limits<double>::infinity()}),
                    std::invalid_argument);
    CHECK_THROWS_AS(gyro.ResetYaw(wpi::units::turn_t{std::numeric_limits<double>::quiet_NaN()}),
                    std::invalid_argument);
    CHECK_THROWS_AS(gyro.ResetYaw(wpi::units::turn_t{std::numeric_limits<double>::max()}), std::invalid_argument);
}

TEST_CASE("Failed Talon transitions disable immediately and invalidate one feedback cycle", "[ctre]") {
    chargerlib::ctre::detail::ControlHealth health;
    int disables = 0, reports = 0;
    auto record = [&](bool ok, int ms) {
        health.Record(ok, [&] { ++disables; }, [&] { ++reports; },
            std::chrono::steady_clock::time_point{} + std::chrono::milliseconds{ms});
    };
    record(true, 0);
    CHECK_FALSE(health.Failed());
    record(false, 20);
    CHECK(health.Failed());
    CHECK(health.ConsumeFailure());
    CHECK_FALSE(health.ConsumeFailure());
    record(false, 40);
    CHECK(disables == 2);
    CHECK(reports == 1);
    CHECK(health.ConsumeFailure());
    record(false, 1020);
    CHECK(reports == 2);
}

TEST_CASE("Phoenix samples require finite values and bounded age", "[ctre]") {
    struct Signal {
        wpi::units::second_t age;
        bool IsValid() const { return true; }
        auto GetLatency() const { return age; }
        auto GetValue() const { return age; }
        const Signal& GetTimestamp() const { return *this; }
    };
    namespace health = chargerlib::ctre::detail;
    CHECK(health::Fresh(Signal{20_ms}));
    CHECK_FALSE(health::Fresh(Signal{110_ms}));
    CHECK_FALSE(health::FiniteSignals(Signal{20_ms}, Signal{wpi::units::second_t{std::numeric_limits<double>::infinity()}}));
}