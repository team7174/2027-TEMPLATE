#include <array>
#include <limits>
#include <stdexcept>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "chargerlib/core/VisionIO.hpp"
#include "wpi/nt/ntcore_cpp.hpp"

using namespace wpi::units::literals;

namespace {
struct LocalCamera {
    wpi::nt::NetworkTableInstance nt = wpi::nt::NetworkTableInstance::Create();
    // NTCore Alpha 8 timestamps are in nanoseconds. Do not change the global clock.
    std::int64_t now = wpi::nt::Now();
    ~LocalCamera() { wpi::nt::NetworkTableInstance::Destroy(nt); }
};
}  // namespace

TEST_CASE("Limelight parses independent capture times and MT1 ambiguity", "[chargerlib][vision]") {
    LocalCamera table;
    chargerlib::LimelightVisionIO camera{table.nt, "camera"};
    auto mt1 = table.nt.GetDoubleArrayTopic("/camera/botpose_wpiblue").Publish();
    auto mt2 = table.nt.GetDoubleArrayTopic("/camera/botpose_orb_wpiblue").Publish();
    auto tv = table.nt.GetDoubleTopic("/camera/tv").Publish();
    auto tx = table.nt.GetDoubleTopic("/camera/tx").Publish();
    auto ty = table.nt.GetDoubleTopic("/camera/ty").Publish();
    auto ta = table.nt.GetDoubleTopic("/camera/ta").Publish();
    // Choose timestamps in the recent past, with a deterministic separation.
    REQUIRE(table.now > 100'000'000);
    const auto time1 = table.now - 20'000'000;
    const auto time2 = table.now - 8'000'000;
    std::array<double, 25> first{2, 3, 0, 0, 0, 90, 35, 2, 0, 2.5, 0.3,
                                5, 0, 0, 0.2, 1, 2, 0.08, 6, 0, 0, 0.4, 2, 3, 0.27};
    std::array<double, 11> second{4, 1, 0, 0, 0, -45, 42, 1, 0, 3.5, 0.4};
    mt1.Set(first, time1);
    mt2.Set(second, time2);
    tv.Set(1, time1);
    tx.Set(10, time1);
    ty.Set(-3, time1);
    ta.Set(0.4, time1);

    chargerlib::VisionInputs sample;
    camera.UpdateInputs(sample);
    CHECK(sample.connected);
    CHECK(sample.hasTarget);
    CHECK(sample.tx == 10_deg);
    CHECK(sample.ty == -3_deg);
    CHECK(sample.ta == 0.4);
    CHECK(sample.megaTag1.pose.X() == 2_m);
    CHECK(sample.megaTag1.pose.Y() == 3_m);
    CHECK(sample.megaTag1.pose.Rotation().Degrees().value() == Catch::Approx(90));
    CHECK(sample.megaTag1.tagCount == 2);
    CHECK(sample.megaTag1.avgTagDistance == 2.5_m);
    CHECK(sample.megaTag1.avgTagArea == 0.3);
    CHECK(sample.megaTag1.maxTagAmbiguity == 0.27);
    CHECK(sample.megaTag2.pose.X() == 4_m);
    CHECK(sample.megaTag2.pose.Rotation().Degrees().value() == Catch::Approx(-45));
    CHECK(sample.megaTag2.tagCount == 1);
    CHECK(sample.megaTag2.avgTagDistance == 3.5_m);
    CHECK(sample.megaTag2.avgTagArea == 0.4);
    CHECK(sample.megaTag1.timestamp.value() == Catch::Approx(time1 / 1e9 - 0.035).margin(1e-9));
    CHECK(sample.megaTag2.timestamp.value() == Catch::Approx(time2 / 1e9 - 0.042).margin(1e-9));
    const auto capture = sample.megaTag2.timestamp;
    camera.UpdateInputs(sample);
    CHECK(sample.megaTag2.timestamp == capture);

    SECTION("Missing and partial tails are unavailable, not zero ambiguity") {
        mt1.Set(std::span{first}.first(18), time1 + 1);
        camera.UpdateInputs(sample);
        CHECK(sample.megaTag1.tagCount == 2);
        CHECK(sample.megaTag1.maxTagAmbiguity == -1.0);
        first[7] = 1;
        mt1.Set(std::span{first}.first(18), time1 + 2);
        camera.UpdateInputs(sample);
        CHECK(sample.megaTag1.maxTagAmbiguity == 0.08);
        first[17] = std::numeric_limits<double>::quiet_NaN();
        mt1.Set(std::span{first}.first(18), time1 + 3);
        camera.UpdateInputs(sample);
        CHECK(sample.megaTag1.maxTagAmbiguity == -1.0);
    }
    SECTION("Malformed arrays do not erase the other stream") {
        first[7] = 2.5;
        mt1.Set(first, time1 + 1);
        camera.UpdateInputs(sample);
        CHECK(sample.megaTag1.tagCount == 0);
        CHECK(sample.megaTag2.timestamp == capture);
        first[7] = 2;
        mt1.Set(first, time1 + 2);
        mt2.Set(std::span{second}.first(9), time2 + 1);
        camera.UpdateInputs(sample);
        CHECK(sample.megaTag1.tagCount == 2);
        CHECK(sample.megaTag2.tagCount == 0);
    }
}

TEST_CASE("Limelight heartbeat progression takes priority over fallback freshness", "[chargerlib][vision]") {
    LocalCamera table;
    chargerlib::LimelightVisionIO camera{table.nt, "front"};
    chargerlib::LimelightVisionIO other{table.nt, "back"};
    chargerlib::VisionInputs sample;
    camera.UpdateInputs(sample);
    CHECK_FALSE(sample.connected);
    auto tv = table.nt.GetIntegerTopic("/front/tv").Publish();
    tv.Set(0, table.now);
    camera.UpdateInputs(sample);
    CHECK(sample.connected);
    CHECK_FALSE(sample.hasTarget);
    REQUIRE(table.now > 1'000'000'000);
    auto hb = table.nt.GetDoubleTopic("/front/hb").Publish();
    hb.Set(2'000'000, table.now - 1'000'000'000);
    camera.UpdateInputs(sample);
    CHECK_FALSE(sample.connected);
    hb.Set(2'000'000, table.now - 2);
    camera.UpdateInputs(sample);
    CHECK_FALSE(sample.connected);
    hb.Set(0, table.now - 1);
    camera.UpdateInputs(sample);
    CHECK(sample.connected);
    other.UpdateInputs(sample);
    CHECK_FALSE(sample.connected);
}

TEST_CASE("Limelight controls use firmware-compatible NT types", "[chargerlib][vision]") {
    LocalCamera table;
    chargerlib::LimelightVisionIO camera{table.nt, "front"};
    auto orientation = table.nt.GetDoubleArrayTopic("/front/robot_orientation_set");
    auto mode = table.nt.GetDoubleTopic("/front/imumode_set");
    auto alpha = table.nt.GetDoubleTopic("/front/imuassistalpha_set");
    auto tags = table.nt.GetDoubleArrayTopic("/front/fiducial_id_filters_set");
    auto pipeline = table.nt.GetDoubleTopic("/front/pipeline");
    auto orientationSub = orientation.Subscribe({});
    auto modeSub = mode.Subscribe(-1);
    auto alphaSub = alpha.Subscribe(-1);
    auto tagSub = tags.Subscribe({});
    auto pipelineSub = pipeline.Subscribe(-1);
    camera.SetRobotOrientation(0.25_tr, -0.5_tps);
    CHECK(orientation.GetTypeString() == "double[]");
    CHECK(orientationSub.Get() == std::vector<double>{90, -180, 0, 0, 0, 0});
    for (int value = 0; value <= 4; ++value) {
        camera.SetIMUMode(value);
        CHECK(modeSub.Get() == value);
    }
    CHECK(mode.GetTypeString() == "double");
    camera.SetIMUAssistAlpha(0.001);
    CHECK(alpha.GetTypeString() == "double");
    CHECK(alphaSub.Get() == 0.001);
    camera.SetValidTagIds(std::array{1, 4, 7});
    CHECK(tags.GetTypeString() == "double[]");
    CHECK(tagSub.Get() == std::vector<double>{1, 4, 7});
    camera.SetValidTagIds({});
    CHECK(tagSub.Get().empty());
    camera.SetPipeline(2);
    CHECK(pipeline.GetTypeString() == "double");
    CHECK(pipelineSub.Get() == 2);
    CHECK_THROWS_AS(camera.SetIMUMode(-1), std::invalid_argument);
    CHECK_THROWS_AS(camera.SetIMUMode(5), std::invalid_argument);
    CHECK_THROWS_AS(camera.SetPipeline(-1), std::invalid_argument);
    CHECK_THROWS_AS(camera.SetIMUAssistAlpha(1.1), std::invalid_argument);
    CHECK_THROWS_AS(camera.SetValidTagIds(std::array{-1}), std::invalid_argument);
    CHECK_THROWS_AS(camera.SetRobotOrientation(wpi::units::turn_t{std::numeric_limits<double>::infinity()}, 0_tps),
                    std::invalid_argument);
    CHECK(modeSub.Get() == 4);
}