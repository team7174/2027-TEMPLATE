#pragma once

// Starter 5: one camera, one filter. No drivetrain hardware belongs here.
#include <array>
#include <functional>
#include <memory>
#include <string>
#include "chargerlib/core/ConnectionAlertMonitor.hpp"
#include "chargerlib/core/StructLogger.hpp"
#include "chargerlib/core/VisionPoseFilter.hpp"
#include "wpi/commands2/SubsystemBase.hpp"

namespace subsystems {
class ExampleVisionSubsystem final : public wpi::cmd::SubsystemBase {
public:
    struct Motion {
        wpi::math::Pose2d pose;
        wpi::units::turns_per_second_t yawRate;
    };
    using Supplier = std::function<Motion()>;
    using Consumer = std::function<void(const wpi::math::Pose2d&, wpi::units::second_t,
                                        const std::array<double, 3>&)>;
    using Clock = std::function<wpi::units::second_t()>;
    static wpi::units::second_t NtNow();
    static constexpr auto cameraName = "limelight-front"; // EDIT HERE: match the NT table.

    // RobotContainer: declare after drivetrain. Preserve image age in Phoenix time.
    // using Vision = subsystems::ExampleVisionSubsystem;
    // Vision vision{[this] { auto s = drivetrain.GetState(); return Vision::Motion{s.Pose, s.Velocity.omega}; },
    //     [this](auto pose, auto time, auto noise) {
    //         auto age = Vision::NtNow() - time;
    //         drivetrain.AddVisionMeasurement(pose, ctre::phoenix6::utils::GetCurrentTime() - age, noise); }};
    ExampleVisionSubsystem(Supplier motion, Consumer accept, std::string name = cameraName);
    ExampleVisionSubsystem(std::unique_ptr<chargerlib::VisionIO> camera, Supplier motion,
                           Consumer accept, Clock now = NtNow, std::string name = cameraName);
    void Periodic() override;
    bool DisconnectAlert() const { return alerts.IsActive(deviceName); }

private:
    std::unique_ptr<chargerlib::VisionIO> io;
    Supplier readMotion;
    Consumer addPose;
    Clock clockNow;
    std::string deviceName;
    chargerlib::VisionPoseFilter filter;
    chargerlib::ConnectionAlertMonitor alerts;
    chargerlib::StructLogger<chargerlib::VisionInputs> inputsLog{"/Subsystems/Vision/Inputs"};
    chargerlib::StructLogger<wpi::math::Pose2d> poseLog{"/Subsystems/Vision/FilteredPose"};
};
}  // namespace subsystems