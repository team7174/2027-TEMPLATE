# Team 7174 · Your first subsystem

A **subsystem** owns one part of the robot. A **command** tells it what to do. Start in simulation, not on a powered robot.

## Which file should I copy?

| I have a… | Copy | Try |
|---|---|---|
| Spinning wheel or roller | [1 · Intake](ExampleIntakeSubsystem.hpp) | Hold to spin, release to stop |
| Arm, wrist, hood, pivot or elevator | [2 · Pivot](ExamplePivotSubsystem.hpp) | Move between limits. For an elevator use `ProfiledLinearMechanism` in meters and establish zero first. |
| Custom sensor or device | [3 · Sensor](ExampleCustomSensorIO.hpp) | Read and log two switches |

## Add a New Subsystem in 5 Minutes

- [ ] **1. Copy** Starter 1 into `src/main/include/subsystems/`. Keep the original in `examples/` for tests.
- [ ] **2. Personalize.** Search for `// EDIT HERE:`. Check CAN IDs, bus, gearing and direction. Use the example names below first, then rename the file and class together (including the constructor and references).
- [ ] **3. Share the battery once.** `Robot` already owns and updates it. Replace these three existing lines, one per file:

| File | Replace | With |
|---|---|---|
| `src/main/include/Robot.hpp` | `RobotContainer container;` | `RobotContainer container{batterySim};` |
| `src/main/include/RobotContainer.hpp` | `RobotContainer();` | `explicit RobotContainer(chargerlib::BatterySimManager& battery);` |
| `src/main/cpp/RobotContainer.cpp` | `RobotContainer::RobotContainer()` | `RobotContainer::RobotContainer(chargerlib::BatterySimManager& battery) : intake{battery}` |

- [ ] **4. Add three lines** at the marked locations. The intake header brings in the battery type. Only simulation uses the battery.

```cpp
// RobotContainer.hpp — with the other includes
#include "subsystems/ExampleIntakeSubsystem.hpp"
// RobotContainer.hpp — inside the class, just below joystick
subsystems::ExampleIntakeSubsystem intake;
// RobotContainer.cpp — in ConfigureBindings(), just below auto teleop = ...;
(teleop && joystick.RightBumper()).WhileTrue(intake.IntakeCommand());
```

**Trying Starter 2 instead?** Substitute `ExamplePivotSubsystem` and `pivot` throughout, including `: pivot{battery}`. Bind `pivot.GoToAngleCommand(wpi::units::turn_t{0.15})` instead of `intake.IntakeCommand()`. Release cuts power, so support a real arm before testing.

**Starter 3 only?** Skip the battery and button. Include `"subsystems/ExampleCustomSensorIO.hpp"` and add `example_sensor::ExampleCustomSensorIO gate;` below `joystick`. It logs automatically.

- [ ] **5. Build, then simulate** from the project root in PowerShell:

```powershell
.\gradlew.bat build
.\gradlew.bat simulateNative
```

- [ ] **6. Watch it.** In Desktop Sim, assign an Xbox controller to port 0, enable Teleop and hold the right bumper. Connect AdvantageScope via NT4 to `localhost`.
  - Roller → graph `velocityTurnsPerSecond` under `/Subsystems/Intake/MotorInputs`. Release and watch it slow down.
  - Pivot → drag `/Telemetry/ExamplePivot` into a Mechanism tab.
  - Sensor → expand `/Subsystems/Gate/Inputs`. Both switches start false; try `gate.SetSimInputs({true, false});` in `ConfigureBindings()`.

## Common Mistakes & How to Fix Them

| Symptom | Fix |
|---|---|
| Laptop looks for hardware | Create real devices only inside `IsReal()`; use simulated devices in `else`. |
| Missing or backwards motor | Disable first. Check bus and CAN ID, then `inverted`. Verify pivot sensors agree before moving. |
| Battery never dips | Pass the same `BatterySimManager` to every `MotorIOSim`; it registers itself. Step each motor once per loop. |
| Live settings at competition | Set `tuningEnabled = false`, rebuild and use tested defaults. |