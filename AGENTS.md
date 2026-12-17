# 2027-TEMPLATE — FRC Team 7174 (Charger Robotics)

Use this guide for robot changes. Paths are relative to the project root.
See `README.md` for setup, deployment and bench checks.

## Project layout and starters

- Read `examples/START_HERE.md` before adding a subsystem or custom IO.
  Copy the appropriate starter; keep the originals intact for tests:
  - `examples/ExampleIntakeSubsystem.hpp` — rollers and hold-to-run commands.
  - `examples/ExamplePivotSubsystem.hpp` — profiled motion and limits.
  - `examples/ExampleCustomSensorIO.hpp` — custom inputs and simulation.
- Put subsystem headers in `src/main/include/subsystems/` and implementations
  in `src/main/cpp/subsystems/`. Keep season-specific commands here, not in the library.
- `Robot` owns lifecycle, telemetry and battery updates. `RobotContainer` owns
  composition and bindings. Bind in `ConfigureBindings()` with mode guards.
- Follow `wpi::cmd::SubsystemBase` and return `wpi::cmd::CommandPtr` from command
  factories. Declare requirements, stop on interruption and discard disabled requests.
- Run the scheduler before updating telemetry. Preserve autonomous cancellation
  on teleop entry and the existing chooser's no-motion option.

## Mandatory logging for every feature and action

- Every new subsystem, custom IO, command and action must record its inputs,
  outputs, setpoints, active state and transitions in WPILib DataLog and
  NetworkTables. Include start, completion, interruption and fault events,
  even for actions that start and finish in one loop.
- Use stable, unique telemetry roots and explicit units. Reuse mechanism
  telemetry for measured inputs and state; add any missing action context.
  Use `chargerlib::StructLogger` for snapshots shared by both sinks.
- Update a persistent `chargerlib::ConnectionAlertMonitor` every cycle with
  each device's unique name and `connected` flag, including on reconnect.
- For moving geometry, publish `wpi::Mechanism2d` via `wpi::telemetry::Log`
  after mechanism updates. Visualization does not replace recorded signals.
- Verify live NT4 data and saved `.wpilog` match logs in AdvantageScope:
  an operator must be able to trace a request through output to measured response.

## Real and simulated IO

- Branch at construction with `wpi::RobotBase::IsReal()`. Construct vendor
  hardware only in the real branch. Use matching models, gearing, inertia and
  configuration in simulation; share mechanism logic across both branches.
- Never create a second `chargerlib::BatterySimManager`. When adding a load,
  pass `Robot`'s `batterySim` by reference through `RobotContainer` to sim IOs.
  Update the constructor declaration, definition and call together as in the guide.
- Declare the battery before the container and owning IO before mechanisms.
  Retain current registrations only while their callback dependencies live.
- `chargerlib::MotorIOSim` self-registers. Register other live supply currents
  once; drive and steer are already counted. Never write battery voltage directly.
- Run mechanism periodic updates even while disabled. Step each simulated plant
  once per interval before the single robot-wide `batterySim.Update()`.

## Protected files and submodule

- Unless explicitly instructed, leave `build.gradle`, `vendordeps/` and all
  Phoenix Tuner X generated swerve files and drivetrain structure untouched,
  including `src/main/include/generated/TunerConstants.hpp` and
  `src/main/cpp/generated/TunerConstants.cpp`. Regenerate the pair together.
- Before changing anything in `ChargerLib/`, read and enforce `ChargerLib/AGENTS.md`.
  It is a separate Git submodule. Review its changes separately from the host pin.

## WPILib 2027 C++ conventions

- Target C++23, WPILib 2027 Alpha 8, SystemCore and Windows 11 Desktop Sim.
  Never infer signatures from earlier seasons. Verify WPILib, CTRE Phoenix 6
  and REVLib with FRC MCP `frc_search` and `frc_verify_code` for 2027 C++.
- On compiler errors, inspect the actual headers resolved by the build or VS Code
  before fixing anything. Local Alpha 8 headers take precedence over older indexes.
- Use `wpi::` where APIs migrated from `frc::`. Use `wpi::MatchState` and
  `wpi::RobotState` rather than legacy driver station calls.
- Use `SetThrottle()` and `Disable()` on WPILib motor controllers.
  Use Telemetry, Tunables and `wpi::tunables::Selectable`, not legacy dashboard APIs.
- Keep public `chargerlib::` interfaces strongly typed with `wpi::units`:
  `turn_t`, `turns_per_second_t`, `volt_t`, `ampere_t` and `meter_t`.

## Verification gate

- Add Catch2 coverage in `src/test/cpp/` for nominal behavior, limits, invalid
  data, disconnects, disable/re-enable and recovery. Simulate changed bindings.
- Exit simulation and run `.\gradlew.bat build` from this root after each logical
  component. Require zero warnings, passing Desktop Debug and Release Catch2
  suites and successful SystemCore Debug and Release cross-compiles and links.
  Report cached tasks separately; `UP-TO-DATE` is not a fresh test run.