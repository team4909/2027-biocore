# 2027-BioCore

> **SystemCore migration in progress.** The root project and its deployment instructions still target roboRIO. Do not use them to deploy to either SystemCore.

### Finding the SystemCore serial numbers

The separate `systemcore/` project is an identification program for WPILib 2027.0.0-alpha-8 and Java 25, matching the observed 2027.0.0-beta17 image (supported image range 14–18). It does not drive the robot. **Deploying it replaces the installed robot program.** Only use this if you can restore the installed program or the controller has no program you need to keep.

1. Connect just one team 4909 controller at a time and keep it disabled.
2. On the configured Mac, use **Terminal → Run Task → SystemCore: Deploy serial reader only (replaces robot program)**. This task requires a local JDK 25 at `systemcore/.gradle/jdk25` (ignored by Git). The standard WPILib deploy button targets the root roboRIO project. Alternatively, with Java 25 selected, run `cd systemcore` from the repository root and `./gradlew deploy` from that directory.
3. In the 2027 Driver Station console, record the value after `SystemCore serial:` alongside the physical robot color. It repeats every five seconds. Check that `Detected chassis:` matches the physical robot. If red reports BLUE, compare the printed local MAC addresses with `red.mac` before using the drivetrain.

### Chassis configuration

Edit [systemcore.properties](src/main/resources/systemcore.properties) and rebuild. **Blue is the default.** To add blue's serial later, enter it after `blue.serial=`. A matching blue serial always selects blue. Leave unavailable serials blank.

At startup, the reader and robot check WPILib first. If it returns an empty serial, they request the local dashboard at `http://127.0.0.1:4800/api/oshash` once. From the connected Mac, check [the controller dashboard response](http://10.49.9.200:4800/api/oshash) for the `serial` field. Red reported `8671f631411e0262`. Confirm the reader prints this value and `Detected chassis: RED` together to verify serial detection on red.

When both the controller serial and `red.serial` are available, they must match for red. Otherwise, red is identified by its Ethernet MAC address observed from the Mac during discovery. Verify this address with the reader on the controller. An unmatched controller uses blue's module IDs, encoder offsets, LED layout and default bus. Red uses CANivore2.

The root project accepts `-Pchassis=red` or `-Pchassis=blue` to override detection. Simulation defaults to blue. The standalone reader always runs automatic detection. Driver Station alliance does not affect either selection.

Full robot deployment still requires compatible vendor libraries and migration of the robot APIs. Check the [WPILib vendor matrix](https://github.com/wpilibsuite/SystemCoreTesting#vendor-libraries). Verify module IDs, steering offsets and direction with the wheels off the ground before driving.

FRC Team 4909's WPILib **2026** robot code for a CTRE Phoenix 6 swerve drivetrain with PathPlanner autonomous routines and PhotonVision AprilTag pose estimation.

> **Repo name vs. season:** the repository is called `2027-biocore`, but `build.gradle`, `settings.gradle`, and `.wpilib/wpilib_preferences.json` all target the **2026** season (GradleRIO 2026.2.1, Java 17). Treat it as a 2026 robot.

---

## Table of contents

- [Overview](#overview)
- [Hardware](#hardware)
- [Software stack](#software-stack)
- [Project layout](#project-layout)
- [Architecture](#architecture)
- [Controls](#controls)
- [Autonomous / PathPlanner](#autonomous--pathplanner)
- [Vision](#vision)
- [Building and deploying](#building-and-deploying)
- [Simulation and logs](#simulation-and-logs)
- [Configuration files](#configuration-files)
- [Troubleshooting](#troubleshooting)
- [Known issues and leftovers](#known-issues-and-leftovers)

---

## Overview

This robot uses:

- **Swerve drive** with CTRE Phoenix 6 `SwerveDrivetrain` (4 TalonFX drive motors, 4 TalonFX steer motors, 4 CANcoders, 1 Pigeon 2).
- **PathPlanner** for path following and auto selection. Named commands are registered for scripted turns.
- **PhotonVision** with two cameras, `frontleftcam` and `frontrightcam`, feeding AprilTag pose estimates into the drivetrain's pose estimator.
- **CTRE HootAutoReplay** for timestamp/joystick replay and **SignalLogger** for drive-state logging.
- A simple `TimedRobot` loop (not AdvantageKit `LoggedRobot`); the command scheduler is run manually.

The autonomous chooser is PathPlanner-only through `AutoBuilder.buildAutoChooser()`.

---

## Hardware

### Drivetrain

The table below describes red. Blue swaps the front-right and back-left module IDs and uses separate encoder offsets. See `frc.robot.generated.TunerConstants` for both configurations.

| Device | CAN ID |
|---|---|
| Pigeon 2 | 0 |
| Front Left drive / steer / encoder | 4 / 44 / 4 |
| Front Right drive / steer / encoder | 1 / 11 / 1 |
| Back Left drive / steer / encoder | 3 / 33 / 3 |
| Back Right drive / steer / encoder | 2 / 22 / 2 |

Geometry and gearing (generated by Tuner X):

- Wheel radius: `2 in`
- Module positions: `±10.25 in` forward/back and `±10.25 in` left/right
- Drive gear ratio: `6.0268`, steer gear ratio: `26.0909`, coupling ratio: `3.8571`
- Speed at 12 V: `5.12 m/s`
- Left side inverted: `false`; right side inverted: `true`
- Steer feedback: `FusedCANcoder`
- Drive/steer current limits: supply `70 A`, steer stator `60 A`

### Cameras

| Camera | Purpose |
|---|---|
| `frontleftcam` | PhotonVision AprilTag pose estimation |
| `frontrightcam` | PhotonVision AprilTag pose estimation |

Both names are case-sensitive and must match the camera names configured on the PhotonVision coprocessor.

---

## Software stack

| Component | Version |
|---|---|
| WPILib / GradleRIO | 2026.2.1 |
| Java | 17 |
| CTRE Phoenix 6 | 26.3.0 |
| PathPlannerLib | 2026.1.2 |
| PhotonLib | v2026.3.4 |
| AdvantageKit | 26.0.2 (annotations/vendordep present; no AK logging used) |
| ChoreoLib | 2026.0.3 (vendordep present; unused) |
| WPILib New Commands | 1.0.0 |

There is **no README/CI/linter** configured; the local Gradle build is the source of truth. JUnit 5 is configured (`useJUnitPlatform`), but `src/test` does not exist yet.

---

## Project layout

```
src/main/java/frc/robot/
├── Main.java                         # RobotBase.startRobot(Robot::new)
├── Robot.java                        # TimedRobot; runs CommandScheduler
├── RobotContainer.java               # Wiring hub (drivetrain, vision, bindings, autos)
├── Telemetry.java                    # NetworkTables + SignalLogger telemetry
├── Constants.java                    # Template leftover (operator port)
├── generated/
│   └── TunerConstants.java           # Tuner X generated swerve config (do not hand-edit)
├── commands/
│   ├── TurnToHeading.java            # Relative heading turn (ProfiledPID)
│   ├── Autos.java                    # Template leftover
│   └── ExampleCommand.java           # Template leftover
└── subsystems/
    ├── CommandSwerveDrivetrain.java  # CTRE drivetrain + PathPlanner helpers
    ├── ExampleSubsystem.java         # Template leftover
    └── vision/
        ├── Vision.java               # Camera manager, filtering, pose consumer
        ├── VisionConstants.java      # Camera names, transforms, thresholds
        ├── VisionIO.java             # IO interface + data records
        ├── VisionIOPhotonVision.java # Real PhotonVision implementation
        ├── VisionIOPhotonVisionSim.java # PhotonVision simulation implementation
        ├── VisionIOLimelight.java    # Limelight implementation (unused)
        └── VisonConsumer.java        # Empty, misspelled leftover (safe to delete)

src/main/deploy/
└── pathplanner/
    ├── settings.json                 # Robot geometry/mass used by PathPlanner
    ├── navgrid.json                  # PathPlanner nav grid
    ├── autos/                        # .auto routines
    └── paths/                        # .path files
```

---

## Architecture

```
Main
 └─ Robot (TimedRobot)
     ├─ HootAutoReplay (timestamp + joystick replay)
     ├─ CommandScheduler.run()
     └─ RobotContainer
         ├─ CommandSwerveDrivetrain (TunerConstants.createDrivetrain())
         ├─ Telemetry (SignalLogger + NetworkTables)
         ├─ Vision (registered as a subsystem)
         │   ├─ VisionIOPhotonVision(frontleftcam)
         │   └─ VisionIOPhotonVision(frontrightcam)
         │       (VisionIOPhotonVisionSim in simulation)
         ├─ AutoBuilder (PathPlanner)
         └─ Xbox controller bindings
```

### Drivetrain

`CommandSwerveDrivetrain` extends the Tuner X generated `TunerSwerveDrivetrain` and implements `Subsystem`. It adds:

- `getRobotRelativeSpeeds()` and `resetPose()` for PathPlanner.
- `applyRequest(...)` helper for `SwerveRequest`s.
- SysId routines.
- `addVisionMeasurement(...)` / `samplePoseAt(...)` overrides that convert FPGA timestamps into the Phoenix timebase.
- Operator-perspective handling for red/blue alliance (affects `FieldCentric` requests, not the raw pose).
- A 4 ms simulation notifier that calls `updateSimState(...)`.

### Vision

`Vision` is a `SubsystemBase` that every loop:

1. Calls `updateInputs()` on each camera IO.
2. Reads `PoseObservation`s and `tagIds`.
3. Rejects observations that have no tags, high ambiguity on single tags (`> 0.3`), unrealistic Z (`> 0.75 m`), or fall outside the field.
4. Computes standard deviations from average tag distance and tag count, scaled by `cameraStdDevFactors`.
5. Sends accepted poses to `drivetrain.addVisionMeasurement(pose, timestamp, stdDevs)`.
6. Publishes tag/robot poses to NetworkTables for AdvantageScope.

In simulation, `VisionIOPhotonVisionSim` registers both cameras with a shared `VisionSystemSim` so the simulated robot can see AprilTags.

---

## Controls

Controller port **0** (`CommandXboxController`).

| Input | Action |
|---|---|
| Left stick | Field-centric translation |
| Right stick | Rotation |
| A (hold) | Swerve drive brake |
| B (hold) | Point wheels in the left-stick direction |
| Back + Y (hold) | SysId dynamic forward |
| Back + X (hold) | SysId dynamic reverse |
| Start + Y (hold) | SysId quasistatic forward |
| Start + X (hold) | SysId quasistatic reverse |
| Back (press) | Re-seed field-centric heading |
| Left bumper | Turn +90° relative (`TurnToHeading`) |
| Right bumper | Turn +180° relative (`TurnToHeading`) |

Speed limits: `MaxSpeed = 1.0 × 5.12 m/s`, `MaxAngularRate = 0.75 rot/s`, with 10% deadbands.

When disabled, an idle request is applied so the modules do not hold a drive request.

---

## Autonomous / PathPlanner

- Autos and paths live in `src/main/deploy/pathplanner/` and are edited with the PathPlanner GUI, not by hand.
- `RobotConfig.fromGUISettings()` reads `deploy/pathplanner/settings.json`. If it is missing/malformed, `configureAutoBuilder()` logs an error and autos are unusable.
- Auto selection is via the SmartDashboard chooser **"Auto Mode"**.
- `shouldFlipPath` is driven by the SmartDashboard chooser **"Manual Mirror Override"**, defaulting to **"Don't Mirror (Blue)"**. Autos do **not** automatically flip for the red alliance unless that option is selected.
- Named commands registered before `configureAutoBuilder()`:
  - `Spin90` → `TurnToHeading(drivetrain, 90.0)`
  - `Spin180` → `TurnToHeading(drivetrain, 180.0)`

Current autos:

- `1 meter + 90 degrees`
- `90 degree auto`
- `180 degree auto`
- `Three Meter Auto`

### Path-following output

`RobotContainer.driveRobotRelative(ChassisSpeeds)` currently applies PathPlanner's **robot-relative** speeds through a `SwerveRequest.FieldCentric`. That request interprets the values as **field-relative**, which is incorrect whenever the robot has a nonzero heading. If path tracking is poor while rotated, switch that method to `SwerveRequest.ApplyRobotSpeeds` (or `RobotCentric` with the same velocities).

---

## Vision

### How it is wired

`RobotContainer` constructs `Vision` with the drivetrain's `addVisionMeasurement` as the consumer:

```java
private final Vision vision = new Vision(
    drivetrain::addVisionMeasurement,
    createCameraIO(VisionConstants.frontLeftCameraName, VisionConstants.robotToFrontLeftCamera),
    createCameraIO(VisionConstants.frontRightCameraName, VisionConstants.robotToFrontRightCamera)
);
```

`createCameraIO(...)` returns `VisionIOPhotonVisionSim` in simulation and `VisionIOPhotonVision` on the real robot. `Vision` is explicitly registered with `CommandScheduler` so its `periodic()` runs even though it has no commands.

### Camera configuration (coprocessor)

For vision to produce poses:

1. The two cameras must be named exactly `frontleftcam` and `frontrightcam`.
2. Each camera needs a pipeline with **AprilTag** detection and 3D solving enabled.
3. The field layout on the coprocessor must match WPILib's 2026 default field (`AprilTagFields.kDefaultField`).

### Robot-to-camera transforms

`VisionConstants.robotToFrontLeftCamera` and `robotToFrontRightCamera` define each camera's pose relative to the robot origin: **+X forward, +Y left, +Z up**.

The current values (`0.30, ±0.28, 0.50` m, no rotation) are **placeholders**. Measure the real mounting positions and angles; wrong transforms produce plausible-looking but biased poses.

Positive pitch about Y tilts a forward-facing camera downward; yaw rotates it left/right.

### Filtering and trust

- `maxAmbiguity = 0.3` (single-tag observations only)
- `maxZError = 0.75 m`
- `linearStdDevBaseline = 0.08 m`, `angularStdDevBaseline = 0.06 rad`
- `cameraStdDevFactors = {1.0, 1.0}`
- MegaTag 2 factors: linear `0.5`, angular `∞` (rotation ignored)

Observations outside field bounds or with no tags are rejected.

### Timestamps

PhotonVision timestamps are in the FPGA timebase. `Vision` passes them through unchanged; `CommandSwerveDrivetrain.addVisionMeasurement` applies `Utils.fpgaToCurrentTime(...)` exactly once. Do not convert them in `Vision`, or measurements will land at the wrong time.

### Logging keys

Vision poses are published to NetworkTables under:

- `Vision/<camera name>/TagPoses`
- `Vision/<camera name>/RobotPoses`
- `Vision/<camera name>/RobotPosesAccepted`
- `Vision/<camera name>/RobotPosesRejected`
- `Vision/Summary/...`

Disconnected cameras raise a WPILib warning `Alert`.

---

## Building and deploying

Run commands from the repository root. On Windows use `.\gradlew.bat`; on Linux/macOS use `./gradlew`.

| Command | Purpose |
|---|---|
| `.\gradlew.bat compileJava` | Fastest compile check |
| `.\gradlew.bat build` | Compile + tests (no tests exist yet) |
| `.\gradlew.bat simulateJava` | Desktop simulation (Sim GUI + simulated DS enabled) |
| `.\gradlew.bat deploy -PteamNumber=4909` | Deploy to the roboRIO |
| `.\gradlew.bat clean` | Clean build outputs |

### Team number

`.wpilib/wpilib_preferences.json` currently contains the placeholder team number **`9999`**. `deploy` reads it directly. Pass `-PteamNumber=4909` to override without editing tracked files.

---

## Simulation and logs

- `Telemetry` calls `SignalLogger.start()` on construction.
- `Robot` uses Phoenix 6 `HootAutoReplay` with timestamp and joystick replay.
- CTRE Hoot logs are written under `logs/` (e.g. `logs/example.hoot`).
- CTRE simulated device state is stored in `ctre_sim/`.
- Both `logs/` and `ctre_sim/` are gitignored. Never commit them.
- Simulation GUI and simulated Driver Station are enabled by default in `build.gradle`.

To try vision in simulation, start `simulateJava`, pick an auto or teleport the simulated robot near AprilTags, and inspect `Vision/*` in AdvantageScope or NetworkTables.

---

## Configuration files

Key files and what to edit:

| File | What it controls |
|---|---|
| `src/main/java/frc/robot/generated/TunerConstants.java` | **Generated by Tuner X** — CAN IDs, bus, encoder offsets, gear ratios, module positions, PID/FF gains, Pigeon ID. Regenerating overwrites hand edits. |
| `src/main/java/frc/robot/subsystems/vision/VisionConstants.java` | Camera names, robot-to-camera transforms, filtering, trust factors |
| `src/main/deploy/pathplanner/settings.json` | Robot width/length, mass, MOI, trackwidth, module positions, drive gearing, max speed |
| `src/main/deploy/pathplanner/autos/*.auto` | Autonomous routines (edit in PathPlanner GUI) |
| `src/main/deploy/pathplanner/paths/*.path` | Path geometry (edit in PathPlanner GUI) |
| `.wpilib/wpilib_preferences.json` | Project year and team number |
| `build.gradle` | GradleRIO version, Java 17, simulation GUI/DS, test config |

**Keep `settings.json` and `TunerConstants.java` geometry consistent.** `TunerConstants` uses module positions of `±10.25 in` (≈ `0.260 m`), while `settings.json` currently lists `±0.273 m`. A mismatch degrades PathPlanner tracking accuracy.

`frcStaticFileDeploy` uses `deleteOldFiles = false`, so renamed or removed deploy assets linger on the roboRIO. Delete stale files manually if behavior seems out of date.

---

## Troubleshooting

### Robot builds/sims but drives wrong on real hardware
Check `generated/TunerConstants.java` first: CAN bus name, device IDs, encoder offsets, `kInvertLeftSide` / `kInvertRightSide`, gear ratios, and wheel radius. Regenerating from Tuner X with the correct robot config is usually safer than hand-editing.

### Autos do not mirror for the red alliance
Expected. Mirroring is manual via the **"Manual Mirror Override"** SmartDashboard chooser.

### Autos do not run
Check that `deploy/pathplanner/settings.json` is present and valid; check the Driver Station console for `Failed to configure PathPlanner AutoBuilder`.

### Path tracking is poor when the robot is rotated
See [Path-following output](#path-following-output): `driveRobotRelative` uses a field-centric request for robot-relative speeds.

### Vision does not update the pose
Check, in order:

1. Camera names match `frontleftcam` / `frontrightcam` exactly.
2. Cameras are connected (watch the WPILib alerts).
3. AprilTag pipelines are active and tags are in view.
4. `VisionConstants` transforms are measured, not placeholders.
5. Field layout matches the 2026 default field.
6. `Vision` is registered with `CommandScheduler` (it is, in `RobotContainer`).

### Pose has plausible drift or turns stop at the wrong angle
Vision yaw corrections depend on correct camera transforms. Also note `TurnToHeading` currently reads `getState().Pose.getRotation()` (fused gyro + vision). For purely relative turns, the gyro heading (`getState().RawHeading` or `drivetrain.getPigeon2().getRotation2d()`) is more stable and immune to mid-turn vision corrections.

### Deploy succeeds but old files remain
`deleteOldFiles = false` in `build.gradle`. Remove stale assets on the roboRIO (`/home/lvuser/deploy`) manually.

---

## Known issues and leftovers

- `commands/Autos.java`, `commands/ExampleCommand.java`, `subsystems/ExampleSubsystem.java`, and `Constants.java` are unused WPILib template leftovers.
- `subsystems/vision/VisonConsumer.java` is empty and misspelled; the real `VisionConsumer` interface lives inside `Vision.java`.
- `VisionIOLimelight.java` is unused (no Limelight on the robot).
- `driveRobotRelative(...)` mixes robot-relative speeds with a field-centric request (see above).
- PathPlanner mirroring is manual, not alliance-aware.
- AdvantageKit, ChoreoLib, and PhotonLib are vendordeps. Only PhotonLib is actively used; AK logging and Choreo trajectories are not integrated.
- The vision camera transforms are placeholders until measured.
- `TurnToHeading` has no velocity feedforward and does not clamp its output to the profiled max angular velocity; it can overshoot or hunt, and it silently times out after 5 seconds.
# 2027-BioCore

FRC Team 4909's WPILib **2026** robot code for a CTRE Phoenix 6 swerve drivetrain with PathPlanner autonomous routines and PhotonVision AprilTag pose estimation.

> **Repo name vs. season:** the repository is called `2027-biocore`, but `build.gradle`, `settings.gradle`, and `.wpilib/wpilib_preferences.json` all target the **2026** season (GradleRIO 2026.2.1, Java 17). Treat it as a 2026 robot. We will update the code to 2027, starting January 10th

---

## Table of contents

- [Overview](#overview)
- [Hardware](#hardware)
- [Software stack](#software-stack)
- [Project layout](#project-layout)
- [Architecture](#architecture)
- [Controls](#controls)
- [Autonomous / PathPlanner](#autonomous--pathplanner)
- [Vision](#vision)
- [Building and deploying](#building-and-deploying)
- [Simulation and logs](#simulation-and-logs)
- [Configuration files](#configuration-files)
- [Troubleshooting](#troubleshooting)
- [Known issues and leftovers](#known-issues-and-leftovers)

---

## Overview

This robot uses:

- **Swerve drive** with CTRE Phoenix 6 `SwerveDrivetrain` (4 TalonFX drive motors, 4 TalonFX steer motors, 4 CANcoders, 1 Pigeon 2).
- **PathPlanner** for path following and auto selection. Named commands are registered for scripted turns.
- **PhotonVision** with two cameras, `frontleftcamera` and `frontrightcamera`, feeding AprilTag pose estimates into the drivetrain's pose estimator.
- **CTRE HootAutoReplay** for timestamp/joystick replay and **SignalLogger** for drive-state logging.
- A simple `TimedRobot` loop (not AdvantageKit `LoggedRobot`); the command scheduler is run manually.

The autonomous chooser is PathPlanner-only through `AutoBuilder.buildAutoChooser()`.

---

## Hardware

### Drivetrain

The table below describes red. Blue swaps the front-right and back-left module IDs and uses separate encoder offsets. See `frc.robot.generated.TunerConstants` for both configurations.

| Device | CAN ID |
|---|---|
| Pigeon 2 | 0 |
| Front Left drive / steer / encoder | 4 / 44 / 4 |
| Front Right drive / steer / encoder | 1 / 11 / 1 |
| Back Left drive / steer / encoder | 3 / 33 / 3 |
| Back Right drive / steer / encoder | 2 / 22 / 2 |

Geometry and gearing (generated by Tuner X):

- Wheel radius: `2 in`
- Module positions: `±10.25 in` forward/back and `±10.25 in` left/right
- Drive gear ratio: `6.0268`, steer gear ratio: `26.0909`, coupling ratio: `3.8571`
- Speed at 12 V: `5.12 m/s`
- Left side inverted: `false`; right side inverted: `true`
- Steer feedback: `FusedCANcoder`
- Drive/steer current limits: supply `70 A`, steer stator `60 A`

### Cameras

| Camera | Purpose |
|---|---|
| `frontleftcamera` | PhotonVision AprilTag pose estimation |
| `frontrightcamera` | PhotonVision AprilTag pose estimation |

Both names are case-sensitive and must match the camera names configured on the PhotonVision coprocessor.

---

## Software stack

| Component | Version |
|---|---|
| WPILib / GradleRIO | 2026.2.1 |
| Java | 17 |
| CTRE Phoenix 6 | 26.3.0 |
| PathPlannerLib | 2026.1.2 |
| PhotonLib | v2026.3.4 |
| AdvantageKit | 26.0.2 (annotations/vendordep present; no AK logging used) |
| ChoreoLib | 2026.0.3 (vendordep present; unused) |
| WPILib New Commands | 1.0.0 |

There is **no README/CI/linter** configured; the local Gradle build is the source of truth. JUnit 5 is configured (`useJUnitPlatform`), but `src/test` does not exist yet.

---

## Project layout

```
src/main/java/frc/robot/
├── Main.java                         # RobotBase.startRobot(Robot::new)
├── Robot.java                        # TimedRobot; runs CommandScheduler
├── RobotContainer.java               # Wiring hub (drivetrain, vision, bindings, autos)
├── Telemetry.java                    # NetworkTables + SignalLogger telemetry
├── Constants.java                    # Template leftover (operator port)
├── generated/
│   └── TunerConstants.java           # Tuner X generated swerve config (do not hand-edit)
├── commands/
│   ├── TurnToHeading.java            # Relative heading turn (ProfiledPID)
│   ├── Autos.java                    # Template leftover
│   └── ExampleCommand.java           # Template leftover
└── subsystems/
    ├── CommandSwerveDrivetrain.java  # CTRE drivetrain + PathPlanner helpers
    ├── ExampleSubsystem.java         # Template leftover
    └── vision/
        ├── Vision.java               # Camera manager, filtering, pose consumer
        ├── VisionConstants.java      # Camera names, transforms, thresholds
        ├── VisionIO.java             # IO interface + data records
        ├── VisionIOPhotonVision.java # Real PhotonVision implementation
        ├── VisionIOPhotonVisionSim.java # PhotonVision simulation implementation
        ├── VisionIOLimelight.java    # Limelight implementation (unused)
        └── VisonConsumer.java        # Empty, misspelled leftover (safe to delete)

src/main/deploy/
└── pathplanner/
    ├── settings.json                 # Robot geometry/mass used by PathPlanner
    ├── navgrid.json                  # PathPlanner nav grid
    ├── autos/                        # .auto routines
    └── paths/                        # .path files
```

---

## Architecture

```
Main
 └─ Robot (TimedRobot)
     ├─ HootAutoReplay (timestamp + joystick replay)
     ├─ CommandScheduler.run()
     └─ RobotContainer
         ├─ CommandSwerveDrivetrain (TunerConstants.createDrivetrain())
         ├─ Telemetry (SignalLogger + NetworkTables)
         ├─ Vision (registered as a subsystem)
         │   ├─ VisionIOPhotonVision(frontleftcamera)
         │   └─ VisionIOPhotonVision(frontrightcamera)
         │       (VisionIOPhotonVisionSim in simulation)
         ├─ AutoBuilder (PathPlanner)
         └─ Xbox controller bindings
```

### Drivetrain

`CommandSwerveDrivetrain` extends the Tuner X generated `TunerSwerveDrivetrain` and implements `Subsystem`. It adds:

- `getRobotRelativeSpeeds()` and `resetPose()` for PathPlanner.
- `applyRequest(...)` helper for `SwerveRequest`s.
- SysId routines.
- `addVisionMeasurement(...)` / `samplePoseAt(...)` overrides that convert FPGA timestamps into the Phoenix timebase.
- Operator-perspective handling for red/blue alliance (affects `FieldCentric` requests, not the raw pose).
- A 4 ms simulation notifier that calls `updateSimState(...)`.

### Vision

`Vision` is a `SubsystemBase` that every loop:

1. Calls `updateInputs()` on each camera IO.
2. Reads `PoseObservation`s and `tagIds`.
3. Rejects observations that have no tags, high ambiguity on single tags (`> 0.3`), unrealistic Z (`> 0.75 m`), or fall outside the field.
4. Computes standard deviations from average tag distance and tag count, scaled by `cameraStdDevFactors`.
5. Sends accepted poses to `drivetrain.addVisionMeasurement(pose, timestamp, stdDevs)`.
6. Publishes tag/robot poses to NetworkTables for AdvantageScope.

In simulation, `VisionIOPhotonVisionSim` registers both cameras with a shared `VisionSystemSim` so the simulated robot can see AprilTags.

---

## Controls

Controller port **0** (`CommandXboxController`).

| Input | Action |
|---|---|
| Left stick | Field-centric translation |
| Right stick | Rotation |
| A (hold) | Swerve drive brake |
| B (hold) | Point wheels in the left-stick direction |
| Back + Y (hold) | SysId dynamic forward |
| Back + X (hold) | SysId dynamic reverse |
| Start + Y (hold) | SysId quasistatic forward |
| Start + X (hold) | SysId quasistatic reverse |
| Back (press) | Re-seed field-centric heading |
| Left bumper | Turn +90° relative (`TurnToHeading`) |
| Right bumper | Turn +180° relative (`TurnToHeading`) |

Speed limits: `MaxSpeed = 1.0 × 5.12 m/s`, `MaxAngularRate = 0.75 rot/s`, with 10% deadbands.

When disabled, an idle request is applied so the modules do not hold a drive request.

---

## Autonomous / PathPlanner

- Autos and paths live in `src/main/deploy/pathplanner/` and are edited with the PathPlanner GUI, not by hand.
- `RobotConfig.fromGUISettings()` reads `deploy/pathplanner/settings.json`. If it is missing/malformed, `configureAutoBuilder()` logs an error and autos are unusable.
- Auto selection is via the SmartDashboard chooser **"Auto Mode"**.
- `shouldFlipPath` is driven by the SmartDashboard chooser **"Manual Mirror Override"**, defaulting to **"Don't Mirror (Blue)"**. Autos do **not** automatically flip for the red alliance unless that option is selected.
- Named commands registered before `configureAutoBuilder()`:
  - `Spin90` → `TurnToHeading(drivetrain, 90.0)`
  - `Spin180` → `TurnToHeading(drivetrain, 180.0)`

Current autos:

- `1 meter + 90 degrees`
- `90 degree auto`
- `180 degree auto`
- `Three Meter Auto`

### Path-following output

`RobotContainer.driveRobotRelative(ChassisSpeeds)` currently applies PathPlanner's **robot-relative** speeds through a `SwerveRequest.FieldCentric`. That request interprets the values as **field-relative**, which is incorrect whenever the robot has a nonzero heading. If path tracking is poor while rotated, switch that method to `SwerveRequest.ApplyRobotSpeeds` (or `RobotCentric` with the same velocities).

---

## Vision

### How it is wired

`RobotContainer` constructs `Vision` with the drivetrain's `addVisionMeasurement` as the consumer:

```java
private final Vision vision = new Vision(
    drivetrain::addVisionMeasurement,
    createCameraIO(VisionConstants.frontLeftCameraName, VisionConstants.robotToFrontLeftCamera),
    createCameraIO(VisionConstants.frontRightCameraName, VisionConstants.robotToFrontRightCamera)
);
```

`createCameraIO(...)` returns `VisionIOPhotonVisionSim` in simulation and `VisionIOPhotonVision` on the real robot. `Vision` is explicitly registered with `CommandScheduler` so its `periodic()` runs even though it has no commands.

### Camera configuration (coprocessor)

For vision to produce poses:

1. The two cameras must be named exactly `frontleftcamera` and `frontrightcamera`.
2. Each camera needs a pipeline with **AprilTag** detection and 3D solving enabled.
3. The field layout on the coprocessor must match WPILib's 2026 default field (`AprilTagFields.kDefaultField`).

### Robot-to-camera transforms

`VisionConstants.robotToFrontLeftCamera` and `robotToFrontRightCamera` define each camera's pose relative to the robot origin: **+X forward, +Y left, +Z up**.

The current values (`0.30, ±0.28, 0.50` m, no rotation) are **placeholders**. Measure the real mounting positions and angles; wrong transforms produce plausible-looking but biased poses.

Positive pitch about Y tilts a forward-facing camera downward; yaw rotates it left/right.

### Filtering and trust

- `maxAmbiguity = 0.3` (single-tag observations only)
- `maxZError = 0.75 m`
- `linearStdDevBaseline = 0.08 m`, `angularStdDevBaseline = 0.06 rad`
- `cameraStdDevFactors = {1.0, 1.0}`
- MegaTag 2 factors: linear `0.5`, angular `∞` (rotation ignored)

Observations outside field bounds or with no tags are rejected.

### Timestamps

PhotonVision timestamps are in the FPGA timebase. `Vision` passes them through unchanged; `CommandSwerveDrivetrain.addVisionMeasurement` applies `Utils.fpgaToCurrentTime(...)` exactly once. Do not convert them in `Vision`, or measurements will land at the wrong time.

### Logging keys

Vision poses are published to NetworkTables under:

- `Vision/<camera name>/TagPoses`
- `Vision/<camera name>/RobotPoses`
- `Vision/<camera name>/RobotPosesAccepted`
- `Vision/<camera name>/RobotPosesRejected`
- `Vision/Summary/...`

Disconnected cameras raise a WPILib warning `Alert`.

---

## Building and deploying

Run commands from the repository root. On Windows use `.\gradlew.bat`; on Linux/macOS use `./gradlew`.

| Command | Purpose |
|---|---|
| `.\gradlew.bat compileJava` | Fastest compile check |
| `.\gradlew.bat build` | Compile + tests (no tests exist yet) |
| `.\gradlew.bat simulateJava` | Desktop simulation (Sim GUI + simulated DS enabled) |
| `.\gradlew.bat deploy -PteamNumber=4909` | Deploy to the roboRIO |
| `.\gradlew.bat clean` | Clean build outputs |

### Team number

`.wpilib/wpilib_preferences.json` currently contains the placeholder team number **`9999`**. `deploy` reads it directly. Pass `-PteamNumber=4909` to override without editing tracked files.

---

## Simulation and logs

- `Telemetry` calls `SignalLogger.start()` on construction.
- `Robot` uses Phoenix 6 `HootAutoReplay` with timestamp and joystick replay.
- CTRE Hoot logs are written under `logs/` (e.g. `logs/example.hoot`).
- CTRE simulated device state is stored in `ctre_sim/`.
- Both `logs/` and `ctre_sim/` are gitignored. Never commit them.
- Simulation GUI and simulated Driver Station are enabled by default in `build.gradle`.

To try vision in simulation, start `simulateJava`, pick an auto or teleport the simulated robot near AprilTags, and inspect `Vision/*` in AdvantageScope or NetworkTables.

---

## Configuration files

Key files and what to edit:

| File | What it controls |
|---|---|
| `src/main/java/frc/robot/generated/TunerConstants.java` | **Generated by Tuner X** — CAN IDs, bus, encoder offsets, gear ratios, module positions, PID/FF gains, Pigeon ID. Regenerating overwrites hand edits. |
| `src/main/java/frc/robot/subsystems/vision/VisionConstants.java` | Camera names, robot-to-camera transforms, filtering, trust factors |
| `src/main/deploy/pathplanner/settings.json` | Robot width/length, mass, MOI, trackwidth, module positions, drive gearing, max speed |
| `src/main/deploy/pathplanner/autos/*.auto` | Autonomous routines (edit in PathPlanner GUI) |
| `src/main/deploy/pathplanner/paths/*.path` | Path geometry (edit in PathPlanner GUI) |
| `.wpilib/wpilib_preferences.json` | Project year and team number |
| `build.gradle` | GradleRIO version, Java 17, simulation GUI/DS, test config |

**Keep `settings.json` and `TunerConstants.java` geometry consistent.** `TunerConstants` uses module positions of `±10.25 in` (≈ `0.260 m`), while `settings.json` currently lists `±0.273 m`. A mismatch degrades PathPlanner tracking accuracy.

`frcStaticFileDeploy` uses `deleteOldFiles = false`, so renamed or removed deploy assets linger on the roboRIO. Delete stale files manually if behavior seems out of date.

---

## Troubleshooting

### Robot builds/sims but drives wrong on real hardware
Check `generated/TunerConstants.java` first: CAN bus name, device IDs, encoder offsets, `kInvertLeftSide` / `kInvertRightSide`, gear ratios, and wheel radius. Regenerating from Tuner X with the correct robot config is usually safer than hand-editing.

### Autos do not mirror for the red alliance
Expected. Mirroring is manual via the **"Manual Mirror Override"** SmartDashboard chooser.

### Autos do not run
Check that `deploy/pathplanner/settings.json` is present and valid; check the Driver Station console for `Failed to configure PathPlanner AutoBuilder`.

### Path tracking is poor when the robot is rotated
See [Path-following output](#path-following-output): `driveRobotRelative` uses a field-centric request for robot-relative speeds.

### Vision does not update the pose
Check, in order:

1. Camera names match `frontleftcamera` / `frontrightcamera` exactly.
2. Cameras are connected (watch the WPILib alerts).
3. AprilTag pipelines are active and tags are in view.
4. `VisionConstants` transforms are measured, not placeholders.
5. Field layout matches the 2026 default field.
6. `Vision` is registered with `CommandScheduler` (it is, in `RobotContainer`).

### Pose has plausible drift or turns stop at the wrong angle
Vision yaw corrections depend on correct camera transforms. Also note `TurnToHeading` currently reads `getState().Pose.getRotation()` (fused gyro + vision). For purely relative turns, the gyro heading (`getState().RawHeading` or `drivetrain.getPigeon2().getRotation2d()`) is more stable and immune to mid-turn vision corrections.

### Deploy succeeds but old files remain
`deleteOldFiles = false` in `build.gradle`. Remove stale assets on the roboRIO (`/home/lvuser/deploy`) manually.

---

## Known issues and leftovers

- `commands/Autos.java`, `commands/ExampleCommand.java`, `subsystems/ExampleSubsystem.java`, and `Constants.java` are unused WPILib template leftovers.
- `driveRobotRelative(...)` mixes robot-relative speeds with a field-centric request (see above).
- PathPlanner mirroring is manual, not alliance-aware.
- AdvantageKit, ChoreoLib, and PhotonLib are vendordeps. Only PhotonLib is actively used; AK logging and Choreo trajectories are not integrated.
- The vision camera transforms are placeholders until measured.
