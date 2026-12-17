# Team 7174 · Your first subsystem

A **subsystem** owns one part of the robot. A **command** tells it what to do. Start in simulation, not on a powered robot.

## Kickoff Day-1 Hardware Checklist

1. Regenerate both `TunerConstants` files in Phoenix Tuner X for the 2027 swerve chassis. Update `src/main/deploy/pathplanner/settings.json` with measured mass, moment of inertia (MOI), dimensions and gearing.
2. Enable real PDH power logging in `Robot.cpp`: replace the hardware `std::nullopt` in `telemetry.Start(...)` with the verified `wpi::CANPort` in a `std::optional`.
3. Copy the mechanism pairs below. Add Superstructure if two or more mechanisms interact. Check every `// EDIT HERE:` hardware constant before enabling.
4. Once Limelights are mounted and wired, copy `ExampleVisionSubsystem`. Set the camera name, camera transform on the Limelight and field bounds in the filter.
5. Review or remove the default **View/Menu + X/Y** SysId bindings in `RobotContainer.cpp` before driver practice and competition.

## Which file should I copy?

| I have a… | Copy | Try |
|---|---|---|
| Intake / Roller | 1 · [header](include/subsystems/ExampleIntakeSubsystem.hpp) + [source](cpp/subsystems/ExampleIntakeSubsystem.cpp) | Hold to spin, release to stop |
| Pivot / Arm | 2 · [header](include/subsystems/ExamplePivotSubsystem.hpp) + [source](cpp/subsystems/ExamplePivotSubsystem.cpp) | Move between limits. For an elevator use `ProfiledLinearMechanism` in meters and establish zero first. |
| Custom Sensor IO | 3 · [header](include/subsystems/ExampleCustomSensorIO.hpp) + [source](cpp/subsystems/ExampleCustomSensorIO.cpp) | Read and log two switches |
| Superstructure State Machine | 4 · [header](include/subsystems/ExampleSuperstructureSubsystem.hpp) + [source](cpp/subsystems/ExampleSuperstructureSubsystem.cpp) | Coordinate Starters 1 and 2; wait for the arm before scoring |
| Limelight Vision | 5 · [header](include/subsystems/ExampleVisionSubsystem.hpp) + [source](cpp/subsystems/ExampleVisionSubsystem.cpp) | Filter MegaTag2 measurements before updating swerve |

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

**Starter 5:** Include its header and paste the five commented wiring lines from it after `drivetrain`. The consumer converts NT capture time to Phoenix time. Use a distinct telemetry root for each additional camera.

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
- [ ] Plot `/ChargerLib/Robot/Disabled`, `/ChargerLib/Match/TimeSeconds` and `/ChargerLib/Power/BatteryVolts` together.
- [ ] Compare the goal and output mode in `/Subsystems/<Name>/State` to voltage and motion in `/Subsystems/<Name>/MotorInputs`.
- [ ] Under `/Subsystems/Superstructure/...` compare `WantedState`, `SystemState`, `AtGoal` and `BlockingReason`.
- [ ] Under `/Subsystems/Vision/...` check `Connected`, `TagCount`, `Accepted` and `RejectionReason`. `FilteredPose` holds the last accepted estimate.
- [ ] Drag `/Telemetry/ExamplePivot` into a Mechanism tab to check the measured angle.

## Common Mistakes & How to Fix Them

| Symptom | Fix |
|---|---|
| Laptop looks for hardware | Create real devices only inside `IsReal()`; use simulated devices in `else`. |
| Missing or backwards motor | Disable first. Check bus and CAN ID, then `inverted`. Verify pivot sensors agree before moving. |
| Battery never dips | Pass the same `BatterySimManager` to every `MotorIOSim`; it registers itself. Step each motor once per loop. |
| Live settings at competition | Set `tuningEnabled = false`, rebuild and use tested defaults. |