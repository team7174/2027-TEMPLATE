#include <limits>
#include <stdexcept>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "chargerlib/core/MotorIOSim.hpp"
#include "wpi/simulation/RoboRioSim.hpp"

using namespace wpi::units::literals;

namespace {
struct FixedSupply {
    wpi::units::volt_t previous = wpi::sim::RoboRioSim::GetVInVoltage();
    explicit FixedSupply(wpi::units::volt_t voltage) { wpi::sim::RoboRioSim::SetVInVoltage(voltage); }
    ~FixedSupply() { wpi::sim::RoboRioSim::SetVInVoltage(previous); }
};

chargerlib::MotorInputs Read(const chargerlib::MotorIO& motor) {
    chargerlib::MotorInputs inputs;
    motor.UpdateInputs(inputs);
    return inputs;
}

void Advance(chargerlib::MotorIOSim& motor, int ticks) {
    for (int i = 0; i < ticks; ++i) {
        motor.Step(20_ms);
    }
}
}  // namespace

TEST_CASE("Motor closes position and velocity loops in mechanism units", "[chargerlib][motor]") {
    FixedSupply supply{12_V};
    chargerlib::BatterySimManager battery;
    chargerlib::MotorIOSim motor{wpi::math::DCMotor::KrakenX60(), 0.01_kg_sq_m, {.gearRatio = 10.0}, battery};
    CHECK(Read(motor).position == 0_tr);
    CHECK(Read(motor).velocity == 0_tps);
    motor.SetPosition(2_tr);
    Advance(motor, 250);
    CHECK(Read(motor).position.value() == Catch::Approx(2.0).margin(0.02));
    CHECK(Read(motor).velocity.value() == Catch::Approx(0.0).margin(0.02));
    motor.SetVelocity(3_tps);
    Advance(motor, 100);
    CHECK(Read(motor).velocity.value() == Catch::Approx(3.0).margin(0.05));
    motor.SetVelocity(-2_tps);
    Advance(motor, 100);
    CHECK(Read(motor).velocity.value() == Catch::Approx(-2.0).margin(0.05));
    const auto snapshot = Read(motor);
    CHECK(Read(motor).position == snapshot.position);
    CHECK(Read(motor).velocity == snapshot.velocity);
}

TEST_CASE("Motor clamps voltage and disables output", "[chargerlib][motor]") {
    FixedSupply supply{5_V};
    chargerlib::BatterySimManager battery;
    chargerlib::MotorIOSim motor{wpi::math::DCMotor::Falcon500(), 0.01_kg_sq_m, {.gearRatio = 8.0}, battery};
    motor.SetVoltage(12_V);
    motor.Step(20_ms);
    CHECK(Read(motor).appliedVoltage == 5_V);
    CHECK(Read(motor).velocity > 0_tps);
    motor.SetVoltage(-12_V);
    Advance(motor, 20);
    CHECK(Read(motor).appliedVoltage == -5_V);
    CHECK(Read(motor).velocity < 0_tps);
    motor.Disable();
    CHECK(Read(motor).appliedVoltage == 0_V);
    motor.Step(20_ms);
    CHECK(Read(motor).currentDraw == 0_A);
    CHECK_THROWS_AS(motor.Step(0_s), std::invalid_argument);
    CHECK_THROWS_AS(motor.SetVelocity(wpi::units::turns_per_second_t{
        std::numeric_limits<double>::infinity()}), std::invalid_argument);
    CHECK_THROWS_AS((chargerlib::MotorIOSim{wpi::math::DCMotor::Falcon500(),
        0.01_kg_sq_m, {.gearRatio = 0.0}, battery}), std::invalid_argument);
}

TEST_CASE("Motor models and gearing affect physics and live motor loads sag the battery", "[chargerlib][motor]") {
    FixedSupply supply{12_V};
    chargerlib::BatterySimManager battery;
    auto response = [&](wpi::math::DCMotor model, double ratio) {
        chargerlib::MotorIOSim motor{model, 0.01_kg_sq_m, {.gearRatio = ratio}, battery};
        motor.SetVoltage(6_V);
        Advance(motor, 100);
        return Read(motor).velocity.value();
    };
    using wpi::math::DCMotor;
    const double kraken = response(DCMotor::KrakenX60(), 8.0);
    const double falcon = response(DCMotor::Falcon500(), 8.0);
    const double vortex = response(DCMotor::NeoVortex(), 8.0);
    CHECK(kraken > 0.0);
    CHECK(falcon > 0.0);
    CHECK(vortex > 0.0);
    CHECK(kraken != Catch::Approx(falcon));
    CHECK(kraken != Catch::Approx(vortex));
    CHECK(falcon != Catch::Approx(vortex));
    CHECK(response(DCMotor::KrakenX60(), 16.0) == Catch::Approx(kraken / 2.0).epsilon(0.02));
    {
        chargerlib::MotorIOSim motor{DCMotor::KrakenX60(), 0.01_kg_sq_m, {.gearRatio = 8.0}, battery};
        motor.SetVoltage(12_V);
        motor.Step(20_ms);
        const auto load = Read(motor).currentDraw.value();
        REQUIRE(load > 0.0);
        battery.Update();
        CHECK(wpi::sim::RoboRioSim::GetVInVoltage().value() == Catch::Approx(12.0 - 0.02 * load));
    }
    battery.Update();
    CHECK(wpi::sim::RoboRioSim::GetVInVoltage().value() == Catch::Approx(12.0));
}