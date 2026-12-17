# 2027-TEMPLATE · Charger Robotics

**New to Team 7174? [Start here: copy your first subsystem in 5 minutes](examples/START_HERE.md).**

Owned and maintained by **FRC Team 7174 (Charger Robotics)**.

This C++23 robot template uses SystemCore, Phoenix Tuner X swerve, PathPlanner and [ChargerLib](ChargerLib/README.md). **Team 7174 is the checked-in default. No competition auto is installed.** Treat the drivetrain configuration as robot-specific, not as a safe default for another chassis.

## First checkout

1. Install Git, the WPILib 2027 C++ environment (including its JDK, Maven artifacts and SystemCore cross-toolchain), and MSVC with the Windows SDK for desktop builds. Open the project root in WPILib VS Code. Use the wrapper, not a system Gradle installation.
2. Match `build.gradle` (GradleRIO **2027.0.0-alpha-8**). `settings.gradle` and `.wpilib/wpilib_preferences.json` use the **2027_alpha7** installer directory. On Windows the local repository is under `%PUBLIC%\wpilib\2027_alpha7\maven`. Check that it contains the Alpha 8 artifacts before troubleshooting source errors. The folder name is not the plugin version.
3. In PowerShell:

```powershell
git clone --recurse-submodules https://github.com/team7174/2027-TEMPLATE.git
cd 2027-TEMPLATE
git submodule status
.\gradlew.bat build
```

For an existing clone missing library headers, run `git submodule update --init --recursive` from the root. After pulling a new parent revision, repeat that command with a clean submodule to match its pin.

### Project tools (template checkout only)

- Run `.\scripts\new_project.ps1 -RepoName Robot2027 -DestParent ..` to clone recursively. Omit the name for a prompt; Enter accepts team 7174. Supply `-TeamNumber 7174` for unattended use, `-TemplateUrl` / `-Ref` for another source, `-SkipBuild` to skip `gradlew.bat test`, or `-Force` to move an existing project to a sibling backup. Only run builds from trusted templates.
- Open [the subsystem generator](tools/subsystem-generator.html) locally for offline previews and a copyable Python command. Notes are comments, not enforced limits. Review the `--wire` diff before adding `--apply`.
- After generating mechanisms, run `python scripts/make_competition_repo.py --dest ../MatchRobot --init-git` (Python 3, standard library). `--remote URL` also initializes Git and sets origin. **`--force` replaces the whole destination.** `-CleanCompetition` on the setup script exports a fresh clone instead. Both exports keep ChargerLib as ordinary source, not a submodule, and omit history, examples, dependent tests and template tools. Submodule and starter instructions below apply only to the original template.

### Team and deployment

The checked-in `teamNumber` in `.wpilib/wpilib_preferences.json` is **7174**. Adopting teams can change that setting in their own checkout or override it **on each invocation**. Replace `<TEAM_NUMBER>` (including the brackets) with your team number in `.\gradlew.bat build -PteamNumber=<TEAM_NUMBER>`. A build override does not carry over to deploy. Verify the Driver Station team, target robot and network before deploying.

After bench review, deploy with `.\gradlew.bat deploy` for the configured team or `.\gradlew.bat deploy -PteamNumber=<TEAM_NUMBER>` for an override. The target uses the default SystemCore hostname for that team. Static deployment copies `src/main/deploy/` to `/home/systemcore/deploy`. **`deleteOldFiles = true` removes obsolete files there**, including old autos and files placed only on the controller. Back up anything needed and keep the reviewed source of truth in the project.

## Where changes belong

| Location | Ownership and use |
| --- | --- |
| `src/main/include/` and `src/main/cpp/` | Edit `Robot.hpp` / `Robot.cpp` for lifecycle and `RobotContainer.hpp` / `RobotContainer.cpp` for composition and bindings. `RobotSupport.hpp` holds shared helpers and the default auto name. |
| `src/main/include/generated/TunerConstants.hpp`, `src/main/cpp/generated/TunerConstants.cpp` | Tuner X output. Regenerate as a pair instead of hand-editing. Keep `tuner-project.json` with the chassis configuration. |
| `src/main/include/subsystems/CommandSwerveDrivetrain.hpp`, `src/main/cpp/subsystems/CommandSwerveDrivetrain.cpp` | Tuner-derived drivetrain with PathPlanner integration. Review and merge rather than overwrite. Add team subsystems alongside it. |
| `src/main/include/SwerveTelemetry.hpp`, `src/main/cpp/SwerveTelemetry.cpp` | Swerve telemetry integration; keep the callback and its owner's lifetime together. |
| `src/main/deploy/` | Static robot files, including PathPlanner settings, navgrid and the autos directory. |
| `src/test/cpp/`, `src/test/resources/` | Catch2 tests and non-deployed fixtures. `main.cpp` in the test directory initializes HAL for test runs. |
| `ChargerLib/` | Separate Git repository. The build compiles its `src/` and exposes its `include/`. Keep season-specific commands and wiring in this robot project. |
| `vendordeps/` | Dependency manifests shared by robot and tests. Change deliberately, not as part of Tuner regeneration. |

## Daily workflow

Run these separately from the root. Exit simulation before rebuilding or replacing binaries.

```powershell
.\gradlew.bat build
.\gradlew.bat simulateNative
```

`build` assembles and tests. Look for both desktop Debug and Release Catch2 results; `GoogleTestExe` in a Gradle task name is the suite wiring, not the test framework. `UP-TO-DATE` is not a fresh run. Check `linkWpilibUserProgramLinuxsystemcoreDebugExecutable` and `linkWpilibUserProgramLinuxsystemcoreReleaseExecutable` for the target binaries. Use `.\gradlew.bat tasks --all` to inspect the local task names.

Desktop support and the simulation GUI are enabled; debug simulation defaults off. Driver Station support is available but not enabled by default. Start disabled, assign the simulated controller to port 0 and check transitions through autonomous, teleop and disabled. The default drive command zeros velocity outside teleop. In teleop, A brakes, B points modules, D-pad up/down requests straight travel and left bumper reseeds heading. **View/Menu plus X/Y invokes SysId**; review or remove those bindings before driver practice.

`RobotContainer` uses `SwerveInputStream` for field-centric teleop. Forward, left and counterclockwise are negative left Y, left X and right X respectively. The stream rescales a 10% radial translation deadband and a 10% turn deadband before applying the speed limits. The commented right-bumper `AimAt` example clears its target on release; leave it off if that button runs a mechanism.

### See what happened

Connect AdvantageScope over NT4 to the running simulator on localhost or to the robot on the team network. For offline review, open a saved `.wpilog` from the run. Match `/ChargerLib/Build/` metadata to the binary (Git fields may be `unknown`). Plot `/ChargerLib/Robot/Disabled`, `/ChargerLib/Match/TimeSeconds` and `/ChargerLib/Power/BatteryVolts` together. Compare a mechanism's `State` with its `MotorInputs` under the telemetry root you configured. NT logging may also show an NT-prefixed copy.

`Robot` starts `TelemetryManager` with `CAN_S0` in simulation and no power-distribution port on hardware. Do not expect `/ChargerLib/Power/ChannelAmps` on the real robot until you verify the wiring and opt in. Keep a single `TunableNumber` per key, enable tuning only for deliberate tests, bound `Get()` and apply units before use. It does not rewrite stored motor gains. Update a persistent `ConnectionAlertMonitor` with each device's unique name and `connected` flag every cycle, including reconnects. See the [compiled examples](ChargerLib/README.md#build-tuning-and-device-health).

**SystemCore diagnostics.** Under `/ChargerLib/System/`, correlate `LoopTimeSeconds` and `LoopOverruns` with `CAN/Utilization`, CAN errors, `NTClientCount` and `NTClients`. Check `CPUPercent`, `RAMPercent`, `TemperatureCelsius` and `DiskFreePercent` on hardware. Negative readings indicate unavailable metrics. `telemetry.LogConsole(...)` records explicit messages, including startup, in `/ChargerLib/Console` and `messages` in the saved log; it does not redirect stdout.

**Moving geometry.** Pivot and elevator use `ArmMotorIOSim` and `ElevatorMotorIOSim` with gravity and hard stops. Both self-register with the shared battery. The pivot calls `UpdateGains` only for changed PID tunables with `tuningEnabled` switched on. Leave this false for competition. In AdvantageScope use the `/Telemetry/` drawing for 2D. In a 3D field tab add the drivetrain pose and assign `/Subsystems/Robot3D/Measured` and `/Subsystems/Robot3D/Setpoint` to the model and its reference copy. `RobotComponent` batches robot-relative `Pose3d` transforms through one `Robot3DPoseLogger` in construction order. Match the model's component origins and order to the code.

**Offline match replay.** See `[replay]` in `src/test/cpp/ExamplesTest.cpp`. The test writes a temporary `.wpilog`, reopens it twice with `LogReplayReader` and compares decisions including duplicate, disconnect and recovery. To inspect a match, open a copy with `LogReplayReader`, call `ForEach<chargerlib::VisionInputs>` on `/Subsystems/Vision/<camera>/Inputs` and feed a fresh `VisionPoseFilter` per camera in record order. Convert record nanoseconds to seconds for evaluation time, preserve the image timestamp and align the logged yaw rate to each sample. The fixture uses zero yaw rate. Never use the current clock for replay.

## Add a subsystem

Run `python scripts/new_subsystem.py` for prompts or provide both `--name` and `--type` for unattended generation:

```powershell
python scripts/new_subsystem.py --name Wrist --type pivot --vendor talonfx --id 32 --bus canivore --ratio 20
python scripts/new_subsystem.py --name Conveyor --type roller --vendor sparkflex --id 21 --follower-id 22 --bus CAN_S0 --ratio 4
python scripts/new_subsystem.py --name Sight --type vision --output-root "$env:TEMP\7174-preview"
python scripts/new_subsystem.py --name Table --type turret --id 41 --wire
python scripts/new_subsystem.py --name Spinner --type flywheel --vendor sparkflex --id 42 --ratio 1 --wire
```

Types: `roller`, `pivot`, `elevator`, `sensor`, `vision`, `superstructure`, `turret`, `flywheel`. Motor options select `talonfx` (Kraken X60), `talonfxs` (NEO JST), `sparkmax` (NEO) or `sparkflex` (Vortex). REV ports are `CAN_S0` through `CAN_S4`; pivot and turret CANcoders use a separate CTRE bus for REV. `superstructure` emits its roller and arm; motor flags configure the roller and the arm uses the same vendor with its own ID and ratio. Sensor and Limelight vision take no motor flags.

Default: create new files and print manual wiring. **`--wire` prints a unified diff without writing anything.** Repeat the same command with `--wire --apply` to create files, edit `RobotContainer` and explicitly include the generated tests only in `wpilibUserProgramCatch2Test`. Wiring requires a template checkout at the output root. Review CAN IDs, follower directions and right-bumper conflicts before enabling.

The seven originals compile only in Catch2. See [starter setup](examples/START_HERE.md) for Limelight simulation, elevator zeroing and turret calibration. `turret` combines `EasyCRT`, `TurretMechanism` and `Robot3DPoseLogger::ComputeChain()`. `flywheel` adapts the roller starter with `FlywheelPreset` for coast mode and speed tolerance.

See the [Kickoff Day-1 Hardware Checklist](examples/START_HERE.md#kickoff-day-1-hardware-checklist). Copy the matching `.hpp` and `.cpp` from `examples/include/subsystems/` and `examples/cpp/subsystems/`. Starter 4 coordinates interacting mechanisms; Starter 5 connects Limelight vision to swerve.

1. Define the subsystem's commands, disabled behavior, limits, and a unique telemetry root. Add a header and implementation in the two `subsystems/` directories. Keep hardware selection out of the mechanism.
2. `RobotContainer` already receives `Robot`'s shared `BatterySimManager&` and stores it as `batterySim`. Declare new loads below that reference, e.g. `subsystems::ExampleIntakeSubsystem intake{batterySim};`. Keep IO before mechanisms and registrations after the objects they read.
3. Branch at construction with `wpi::RobotBase::IsReal()`. Create the appropriate vendor adapter on hardware and `MotorIOSim` with the matching model, inertia, `MotorConfig` and shared manager on desktop. Store the owning IO and retain a non-owning simulation pointer only for the simulated branch. See [Intake](ChargerLib/README.md#hardware-and-simulation-wiring).
4. In subsystem periodic, advance profiles with elapsed seconds and call roller `Periodic()` even when disabled. Stop on interruption; require a fresh command after a fault. Bind commands in `ConfigureBindings()` with subsystem requirements and mode guards.
5. Step each plant once per simulation interval before the robot-wide `batterySim.Update()`. Only plants without automatic registration need a retained `BatterySimManager::Registration` reading live supply amps. `Robot` already registers drive and steer via `robot::DriveSupplyCurrent`; do not count them twice or write battery voltage yourself.
6. Add Catch2 cases under `src/test/cpp/` for normal behavior, disable/re-enable, disconnect, invalid measurements and limits. Run the build, simulate the bindings and inspect telemetry before bench testing.

To retire a subsystem, remove bindings, auto events and commands first. Remove callbacks and current registrations before their owners, then remove construction, sources and obsolete tests. Keep shared infrastructure used by other mechanisms. Rebuild and check that no stale command or dashboard selection still references it.

## Install a competition autonomous routine

1. Check `src/main/deploy/pathplanner/settings.json` against the actual robot and review `navgrid.json`. `CommandSwerveDrivetrain::ConfigureAutoBuilder()` loads GUI settings and configures the builder when the drivetrain is constructed.
2. Save reviewed `.auto` files in `src/main/deploy/pathplanner/autos/` and create `src/main/deploy/pathplanner/paths/` for the referenced `.path` files. Keep `autos/` present even when empty of autos. Resolve all event commands before building the chooser.
3. `RobotContainer` already calls `pathplanner::AutoBuilder::buildAutoChooser(robot::kDefaultAuto)` and publishes `Auto Mode` with `wpi::tunables::Publish`. Do not add a second chooser. Leave `robot::kDefaultAuto` in `src/main/include/RobotSupport.hpp` empty for no motion, or set it to a reviewed auto name without `.auto`. Restart the program to rebuild the selection list.
4. Select the routine while disabled. `GetAutonomousCommand()` returns the selection; `AutonomousInit()` schedules a non-null command and `TeleopInit()` cancels it. Verify start pose, field orientation, alliance handling, events, interruption and the no-motion option in sim before deploying.

The examples `Tests.path`, `autos/Tests.auto` and `paths/SimplePath.path` are under **`src/test/resources/pathplanner/`**, not the deploy tree. Removing a competition auto means dropping its chooser default if applicable and deleting only paths no other routine references. Redeploy to clear old files.

## Maintain dependencies and generated code

**Vendordeps.** The checkout includes `CommandsV2.json`, `PathplannerLibSystemCoreAlpha.json` (2027.0.0-alpha-4.1), `Phoenix6-26.70.0-alpha-2.json` and `REVLib.json` (2027.0.0-alpha-9). Add the manufacturer's compatible SystemCore C++ manifest through WPILib vendor dependency management, review the resulting JSON and check desktop libraries too. Replace obsolete versions rather than keeping duplicates. Build both platforms before using a new API.

- **CTRE only:** remove or migrate `src/test/cpp/REVAdaptersTest.cpp` and any team SPARK consumers before removing `REVLib.json`. Unincluded ChargerLib adapter headers can stay.
- **REV only:** first replace Phoenix swerve, generated constants, swerve telemetry, drive commands, PathPlanner callbacks and the drive-current hook as a unit. Migrate `CTREAdaptersTest.cpp` and `CTRESensorAdaptersTest.cpp` under `src/test/cpp/`. Search the whole robot and tests for remaining Phoenix references before dropping the manifest. Changing a mechanism's motor alone is insufficient.
- **No PathPlanner:** replace chooser construction and selection with a safe autonomous policy, remove drivetrain builder integration and related dependencies, then remove unused deploy assets and the manifest. Preserve autonomous cancellation. Keep Commands V2 while using the command scheduler.

**Update ChargerLib.** Start with clean working trees. Run `git -C ChargerLib fetch --tags`, inspect `git -C ChargerLib tag --list` and review changes against the current pin. Use `git -C ChargerLib switch --detach v2027.0.0-kickoff` as a syntax example, substituting the reviewed tag or SHA. Run the full build and simulation, inspect `git diff --submodule=log`, then record the tested gitlink in the parent review. A submodule checkout alone does not update teammates. To return to the parent's pin with a clean submodule, run `git submodule update --init --recursive`.

To replace the library entirely, migrate `Robot` telemetry, battery aggregation and all library consumers/tests first. Remove its source and header roots from the robot and test build configuration, then retire the gitlink and `.gitmodules` entry after preserving any local library work. Verify a fresh recursive clone.

**Regenerate swerve safely.** Save a clean baseline and generate into a separate directory with Phoenix Tuner X. Check module order, bus, IDs, gear ratios, wheel dimensions, offsets, inversion and gyro orientation. Diff against the two generated constants files and merge other changes selectively. Never replace the entire robot tree with the export. Confirm:

- `RobotContainer` constructs the telemetry logger before the drivetrain, registers telemetry, retains mode guards and publishes the chooser after builder configuration.
- `Robot` retains simulation-only `driveLoad`, `telemetry.Start`, scheduler then `telemetry.Update()` in `RobotPeriodic`, and exactly one `batterySim.Update()` in `SimulationPeriodic`.
- The test entry-point guard, autonomous scheduling, teleop cancellation and utility cancellation remain intact. Rebuild and simulate before powering the changed chassis.

## Bench commissioning

- [ ] Secure the robot with wheels clear and mechanisms supported. Verify team, firmware, CAN buses, unique IDs, DIO channels, controller ports and emergency disable access.
- [ ] Check module order, absolute readings, inversion, gyro sign and measured output units before low-power motion. Confirm current limits for each controller type.
- [ ] At mechanical zero record the pivot encoder reading after sensor configuration. Set `absoluteZeroOffset` once. Check startup calibration, soft limits, cross-check failure and fresh-command recovery. Software limits do not stop inertia.
- [ ] If using vision, verify Limelight firmware, NT4 server/team and camera name, heartbeat progress, camera transform, field frame, yaw sign and capture age. Confirm malformed MT2 is rejected.
- [ ] Check simulated load and voltage sag against expected supply current. On hardware inspect battery condition, connectors and voltage under controlled load. Exercise disconnect alerts and recovery safely, with outputs disabled.

## Before every match

- [ ] Confirm team, deployed build, charged battery, secure connections and no unexplained alerts.
- [ ] Verify joystick assignment, heading, mechanism zero and calibration. Disable tuning and unintended characterization bindings.
- [ ] Confirm alliance, starting location and `Auto Mode` with the drive team; use no motion if uncertain. Check the disabled state and live telemetry before handing off.

## Licenses

Charger Robotics contributions use the [MIT License](LICENSE). See also [ChargerLib's license](ChargerLib/LICENSE) and the retained [WPILib BSD notice](WPILib-License.md). WPILib, vendor SDKs and other third-party components remain subject to their own licenses and attribution requirements.