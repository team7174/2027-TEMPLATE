#pragma once

#include <cmath>
#include <utility>

#include "wpi/units/current.hpp"

namespace robot {
// PathPlanner uses a no-op when the default name is empty.
inline constexpr char kDefaultAuto[] = "";

template <typename Command, typename Scheduler>
void CancelAuto(Command*& active, Scheduler& scheduler) {
    if (auto* previous = std::exchange(active, nullptr)) scheduler.Cancel(previous);
}

// Read Phoenix's simulation API on the battery thread. Never share a mutable
// status signal or write the battery registry from the swerve notifier.
template <typename Modules>
wpi::units::ampere_t DriveSupplyCurrent(const Modules& modules) {
    wpi::units::ampere_t sum{};
    for (const auto& module : modules) {
        for (auto load : {module->GetDriveMotor().GetSimState().GetSupplyCurrent(),
                          module->GetSteerMotor().GetSimState().GetSupplyCurrent()}) {
            if (std::isfinite(load.value()) && load.value() > 0) sum += load;
        }
    }
    return sum;
}
}  // namespace robot