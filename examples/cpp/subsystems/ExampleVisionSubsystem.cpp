#include "subsystems/ExampleVisionSubsystem.hpp"

#include <stdexcept>
#include <utility>
#include "SubsystemTelemetry.hpp"
#include "wpi/nt/ntcore_cpp.hpp"

namespace subsystems {
namespace {
using namespace wpi::units::literals;
// EDIT HERE: example bounds only. Use the season's blue-origin field dimensions.
const chargerlib::VisionPoseFilterConfig field{
    .maxX = 17_m, .maxY = 9_m, .allowMegaTag1Fallback = false};

std::string_view ReasonName(chargerlib::VisionRejectReason reason) {
    using enum chargerlib::VisionRejectReason;
    switch (reason) {
        case None: return "None";
        case Disconnected: return "Disconnected";
        case NoTags: return "NoTags";
        case NonFinite: return "NonFinite";
        case InvalidTimestamp: return "InvalidTimestamp";
        case FutureTimestamp: return "FutureTimestamp";
        case StaleTimestamp: return "StaleTimestamp";
        case DuplicateTimestamp: return "DuplicateTimestamp";
        case OutOfOrderTimestamp: return "OutOfOrderTimestamp";
        case OutOfBounds: return "OutOfBounds";
        case ExcessiveYawRate: return "ExcessiveYawRate";
        case InvalidDistance: return "InvalidDistance";
        case TooFarSingleTag: return "TooFarSingleTag";
        case TooFarMultiTag: return "TooFarMultiTag";
        case TagAreaTooSmall: return "TagAreaTooSmall";
        case MissingAmbiguity: return "MissingAmbiguity";
        case HighAmbiguity: return "HighAmbiguity";
        case InsufficientTagsForHeading: return "InsufficientTagsForHeading";
        case MalformedMegaTag2: return "MalformedMegaTag2";
    }
    return "Unknown";
}
}  // namespace

wpi::units::second_t ExampleVisionSubsystem::NtNow() {
    // Alpha 8 NT timestamps are nanoseconds, just like LimelightVisionIO's clock.
    return wpi::units::second_t{static_cast<double>(wpi::nt::Now()) * 1e-9};
}

ExampleVisionSubsystem::ExampleVisionSubsystem(Supplier motion, Consumer accept, std::string name)
    : ExampleVisionSubsystem{std::make_unique<chargerlib::LimelightVisionIO>(name),
                             std::move(motion), std::move(accept), NtNow, name} {}

ExampleVisionSubsystem::ExampleVisionSubsystem(std::unique_ptr<chargerlib::VisionIO> camera,
        Supplier motion, Consumer accept, Clock now, std::string name)
    : io{std::move(camera)}, readMotion{std::move(motion)}, addPose{std::move(accept)},
      clockNow{std::move(now)}, deviceName{std::move(name)}, filter{field} {
    if (!io || !readMotion || !addPose || !clockNow || deviceName.empty()) {
        throw std::invalid_argument{"Vision needs a named camera, motion, pose consumer and clock"};
    }
    robot::RegisterSubsystemTelemetry("/Subsystems/Vision");
}

void ExampleVisionSubsystem::Periodic() {
    using wpi::telemetry::Log;
    const auto motion = readMotion();
    const wpi::units::turn_t yaw{motion.pose.Rotation().Radians()};
    io->SetRobotOrientation(yaw, motion.yawRate);
    chargerlib::VisionInputs inputs;
    io->UpdateInputs(inputs);
    alerts.Update(deviceName, inputs.connected);
    const auto result = filter.Evaluate(inputs, motion.yawRate,
        chargerlib::VisionFilterMode::EnabledTracking, clockNow());
    inputsLog.Log(inputs);
    Log("/Subsystems/Vision/YawTurns", yaw.value());
    Log("/Subsystems/Vision/YawTurnsPerSecond", motion.yawRate.value());
    Log("/Subsystems/Vision/Connected", inputs.connected);
    Log("/Subsystems/Vision/TagCount", inputs.megaTag2.tagCount);
    Log("/Subsystems/Vision/Accepted", result.measurement.has_value());
    Log("/Subsystems/Vision/RejectionReason", ReasonName(result.reason));
    // Leave the last good pose on the field rather than drawing a fake origin.
    if (!result.measurement) return;
    const auto& m = *result.measurement;
    poseLog.Log(m.pose);
    Log("/Subsystems/Vision/CaptureSeconds", m.timestamp.value());
    Log("/Subsystems/Vision/XYStdDevMeters", m.xyStdDev);
    Log("/Subsystems/Vision/ThetaStdDevRadians", m.thetaStdDev);
    addPose(m.pose, m.timestamp, {m.xyStdDev, m.xyStdDev, m.thetaStdDev});
}
}  // namespace subsystems