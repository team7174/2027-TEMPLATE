# Team 7174 · Your first subsystem

A **subsystem** owns one part of the robot. A **command** tells it what to do. Start in simulation, not on a powered robot.

## Kickoff Day-1 Hardware Checklist

1. Regenerate both `TunerConstants` files in Phoenix Tuner X for the 2027 swerve chassis. Update `src/main/deploy/pathplanner/settings.json` with measured mass, moment of inertia (MOI), dimensions and gearing.
2. Enable real PDH power logging in `Robot.cpp`: replace the hardware `std::nullopt` in `telemetry.Start(...)` with the verified `wpi::CANPort` in a `std::optional`.
3. Copy the mechanism pairs below. Add Superstructure if two or more mechanisms interact. Check every `// EDIT HERE:` hardware constant before enabling.
4. Once Limelights are mounted and wired, copy `ExampleVisionSubsystem`. Set the camera name, camera transform on the Limelight and field bounds in the filter.
5. Review or remove the default **View/Menu + X/Y** SysId bindings in `RobotContainer.cpp` before driver practice and competition.

## Fastest route: generate a subsystem

Need a checkout? Run `.\scripts\new_project.ps1 -DestParent ..` and enter a repo name and team (default 7174). It clones submodules and runs `gradlew.bat test` unless you pass `-SkipBuild`.

Open [Team 7174's offline generator](../tools/subsystem-generator.html) in a browser. Preview the files, then run the copied command from the template root. Notes don't change limits. Finish generating before `python scripts/make_competition_repo.py --dest ../MatchRobot`: the standalone copy keeps ChargerLib sources but removes examples and tools. Use `-CleanCompetition` during setup only if you want that stripped layout immediately.

From the project root run `python scripts/new_subsystem.py` and answer the prompts, or use flags:

```powershell
python scripts/new_subsystem.py --name Lift --type elevator --vendor talonfx --id 34 --follower-id 35 --bus canivore --ratio 10
python scripts/new_subsystem.py --name Table --type turret --id 41 --wire
python scripts/new_subsystem.py --name Table --type turret --id 41 --wire --apply
```

Python 3 only, no packages. Without `--wire`, the script creates the header, source and Catch2 test and prints manual wiring (include, member below `batterySim`, binding below `auto teleop`). `--wire` previews **all** changes without writing; repeat with `--apply` to generate files, wire the container and register tests only in `wpilibUserProgramCatch2Test`. For wiring, `--output-root` must contain a template checkout. Existing generated files are never overwritten.

Sensors and cameras run periodically without a button. Motor commands default to the right bumper. Remap competing bindings and verify every ID, bus, sensor zero, gain and limit before enabling.

## Which file should I copy?

| I have a… | Copy | Try |
|---|---|---|
| Intake / Roller | 1 · [header](include/subsystems/ExampleIntakeSubsystem.hpp) + [source](cpp/subsystems/ExampleIntakeSubsystem.cpp) | Hold to spin, release to stop |
| Pivot / Arm | 2 · [header](include/subsystems/ExamplePivotSubsystem.hpp) + [source](cpp/subsystems/ExamplePivotSubsystem.cpp) | Move against gravity with `ArmMotorIOSim`; PID tuning defaults off |
| Custom Sensor IO | 3 · [header](include/subsystems/ExampleCustomSensorIO.hpp) + [source](cpp/subsystems/ExampleCustomSensorIO.cpp) | Read and log two switches |
| Superstructure State Machine | 4 · [header](include/subsystems/ExampleSuperstructureSubsystem.hpp) + [source](cpp/subsystems/ExampleSuperstructureSubsystem.cpp) | Coordinate Starters 1 and 2; wait for the arm before scoring |
| Limelight Vision | 5 · [header](include/subsystems/ExampleVisionSubsystem.hpp) + [source](cpp/subsystems/ExampleVisionSubsystem.cpp) | Filter MegaTag2 measurements before updating swerve |
| Elevator | 6 · [header](include/subsystems/ExampleElevatorSubsystem.hpp) + [source](cpp/subsystems/ExampleElevatorSubsystem.cpp) | Profile height in meters with gravity and end stops |
| Turret | 7 · [header](include/subsystems/ExampleTurretSubsystem.hpp) + [source](cpp/subsystems/ExampleTurretSubsystem.cpp) | Compare two absolute pinions with unwrapped motor feedback |
| Flywheel | Generate `--type flywheel` from Starter 1 | `SpinCommand()` uses `FlywheelPreset` for coast and speed tolerance |

The **WCP ThroughBore by CANcoder** uses `CANcoderIO`, not a duty-cycle input. Set the absolute offset once.

## Add a New Subsystem in 5 Minutes

- [ ] **1. Copy both files** from the project root. Keep the originals for tests. No include-path edits are needed.

```powershell
Copy-Item examples/include/subsystems/ExampleIntakeSubsystem.hpp src/main/include/subsystems/
Copy-Item examples/cpp/subsystems/ExampleIntakeSubsystem.cpp src/main/cpp/subsystems/
```

- [ ] **2. Personalize.** Search for `// EDIT HERE:`. Check CAN IDs, bus, gearing and direction. The examples below show the starter names. Before building, give your copy a unique class name (including constructors, destructors and references) so it doesn't collide with the original in Catch2. Keep the filenames and include paths unchanged for the first run. For Starter 3, rename the `example_sensor` namespace too.
- [ ] **3. Add three lines** in `RobotContainer`. The shared `batterySim` reference is already there.

```cpp
// RobotContainer.hpp — with the other includes
#include "subsystems/ExampleIntakeSubsystem.hpp"
// RobotContainer.hpp — below the batterySim reference
subsystems::ExampleIntakeSubsystem intake{batterySim};
// RobotContainer.cpp — in ConfigureBindings(), just below auto teleop = ...;
(teleop && joystick.RightBumper()).WhileTrue(intake.IntakeCommand());
```

**Trying Starter 2 instead?** Declare `subsystems::ExamplePivotSubsystem pivot{batterySim};` and bind `pivot.GoToAngleCommand(wpi::units::turn_t{0.15})`. Release cuts power, so support a real arm before testing.

**Starter 3 only?** Skip the battery and button. Include `"subsystems/ExampleCustomSensorIO.hpp"` and add `example_sensor::ExampleCustomSensorIO gate;` below `joystick`. It logs automatically.

**Starter 4:** Include its header and declare `subsystems::ExampleSuperstructureSubsystem superstructure{intake, pivot};` after both mechanisms. Replace individual bindings with coordinator requests. Use `superstructure.ScoreWhenReadyCommand()` with `WhileTrue`. For auto, include `pathplanner/lib/auto/NamedCommands.h` and register before building the chooser. Bound the hold time so the event ends:

```cpp
pathplanner::NamedCommands::registerCommand("Score", superstructure.ScoreWhenReadyCommand().WithTimeout(3_s));
```

**Starter 5:** Include its header and paste the commented wiring after `drivetrain`. The consumer preserves capture age in Phoenix time. For two cameras pass `std::vector<Vision::CameraConfig>{{"limelight-front"}, {"limelight-back"}}` as argument three. Set each simulated `cameraToRobot` transform and replace sample tags with field coordinates. `LimelightVisionIOSim` uses the supplied drivetrain pose, not independent ground truth. On hardware configure the mount on each Limelight.

**Starter 6:** Declare `subsystems::ExampleElevatorSubsystem lift{batterySim};` and bind `lift.GoToHeightCommand(wpi::units::meter_t{0.4})` with `WhileTrue`. Establish zero at the bottom before starting; there is no automatic homing. Verify drum radius and carriage mass in `ElevatorMotorIOSim`. Support the load: release cuts power and gravity still acts.

**Starter 7:** Bind `GoToAngleCommand(wpi::units::turn_t{0.1})` with `WhileTrue`. Zero both CANcoders and the motor at the same mechanical reference. Check pinion direction, tooth counts and cable limits; travel must be narrower than `EasyCRT::Period()`. The CRT check does not zero the motor. A disagreement or disconnect stops motion; release and press again after recovery. `TurretMechanism` selects the nearest allowed wrapped heading. `Robot3DPoseLogger::ComputeChain()` places the tip relative to the platform; compare both entries in the measured and setpoint arrays.

- [ ] **4. Build, then simulate** from the project root in PowerShell:

```powershell
.\gradlew.bat build
.\gradlew.bat simulateNative
```

- [ ] **5. Watch it.** In Desktop Sim, assign an Xbox controller to port 0, enable Teleop and hold the right bumper. Connect AdvantageScope via NT4 to `localhost`.
  - Roller → graph `velocityTurnsPerSecond` under `/Subsystems/Intake/MotorInputs`. Release and watch it slow down.
  - Pivot → drag `/Telemetry/ExamplePivot` into a Mechanism tab.
  - Sensor → expand `/Subsystems/Gate/Inputs`. Both switches start false; try `gate.SetSimInputs({true, false});` in `ConfigureBindings()`.

## Debug Any Mechanism in 30 Seconds (AdvantageScope)

Use live NT4 or open the saved `.wpilog`. Compare the same time window in both.

- [ ] Check `/ChargerLib/Build/` and connection Alerts first. Is this the right build and is the device online?
- [ ] Compare `/ChargerLib/System/LoopTimeSeconds`, `/ChargerLib/System/CAN/Utilization` and `/ChargerLib/System/NTClients`. Read `/ChargerLib/Console` in the saved log for startup and explicit messages.
- [ ] Plot `/ChargerLib/Robot/Disabled`, `/ChargerLib/Match/TimeSeconds` and `/ChargerLib/Power/BatteryVolts` together.
- [ ] Compare the goal and output mode in `/Subsystems/<Name>/State` to voltage and motion in `/Subsystems/<Name>/MotorInputs`.
- [ ] Under `/Subsystems/Superstructure/...` compare `WantedState`, `SystemState`, `AtGoal` and `BlockingReason`.
- [ ] Under `/Subsystems/Vision/<camera>/` check `Connected`, `TagCount`, `Accepted` and `RejectionReason`. `FilteredPose` holds the last accepted estimate.
- [ ] Drag `/Telemetry/ExamplePivot` or `/Telemetry/ExampleElevator` into a Mechanism tab. In 3D compare `/Subsystems/Robot3D/Measured` with `/Subsystems/Robot3D/Setpoint` as robot-relative components in construction order. Generated drawings use the supplied name instead of `ExamplePivot` or `ExampleElevator`.

## Common Mistakes & How to Fix Them

| Symptom | Fix |
|---|---|
| Laptop looks for hardware | Create real devices only inside `IsReal()`; use simulated devices in `else`. |
| Missing or backwards motor | Disable first. Check bus and CAN ID, then `inverted`. Verify pivot sensors agree before moving. |
| Battery never dips | Pass the same `BatterySimManager` to every `MotorIOSim`; it registers itself. Step each motor once per loop. |
| Live settings at competition | Set `tuningEnabled = false`, rebuild and use tested defaults. |