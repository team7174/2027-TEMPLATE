# ChargerLib & 2027-TEMPLATE (FRC 2027 C++23) Rules

## Target Environment
- Language: C++23, WPILib 2027 Alpha 8 (Systemcore), Catch2 unit tests, Desktop Sim enabled, Windows 11.
- NEVER assume 2024–2026 WPILib APIs from memory.
- Verify WPILib, CTRE Phoenix 6, and REVLib APIs with the `FRC` MCP server (`frc_search` / `frc_verify_code`) specifying "2027 C++".
- Whenever a compiler error occurs, inspect the real local headers listed in `.vscode/c_cpp_properties.json` before fixing—do not guess signatures across retries.

## 2027 WPILib C++ Conventions
- Use `wpi::` namespaces wherever WPILib migrated from `frc::`.
- Use `MatchState` / `RobotState` instead of legacy `DriverStation` calls.
- Use `setThrottle()` / `Disable()` instead of `Set()` / `StopMotor()`.
- Use 2027 Telemetry / Tunables / Selectable APIs (not `SmartDashboard` / `Sendable`).
- Keep all public `chargerlib::` interfaces strongly typed with WPILib `units` (`units::turn_t`, `units::turns_per_second_t`, `units::volt_t`, `units::ampere_t`, `units::meter_t`).

## Project & ChargerLib Architecture
- `2027-TEMPLATE` uses Phoenix Tuner X generated swerve code—preserve `TunerConstants` and generated swerve structure unless explicitly asked to modify them.
- All library code lives in `ChargerLib/` under namespace `chargerlib` (vendor adapters in `chargerlib::ctre`, `chargerlib::rev`, `chargerlib::studica`).
- `ChargerLib/include/chargerlib/core/` and `ChargerLib/src/` MUST have ZERO third-party vendor dependencies (WPILib only).
- `ChargerLib/include/chargerlib/vendors/` MUST be header-only adapters so teams only compile the vendors they `#include`.
- All simulated mechanisms MUST register their live current draw with `chargerlib::BatterySimManager` instead of writing simulated battery voltage directly.

## Build & Verification Discipline
- Run `.\gradlew.bat build` after each logical component to compile and execute Catch2 unit tests.
