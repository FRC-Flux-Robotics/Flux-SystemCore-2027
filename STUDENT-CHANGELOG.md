# FLUX 10413 — Student Changelog (`STUDENT-CHANGELOG.md`)

## 2026-12-21 — `SC-12` Fix: 20 ms (`50 Hz`) SystemCore Loop Alignment
* **🔧 What Changed:** Set `loopPeriodMs` from `5` to `20` for `COMP_2027` and `PRACTICE_2027` in `src/main/deploy/configs/parameters.csv` and pinned both profiles in `Tier2DeterministicSolversTest`.
* **🎮 How It Affects Sim/Robot:** Aligns the `50 Hz` main loop with `ModuleIOSim` and `MechanismIOSim` (`20 ms` steps) so simulated drive distance matches commanded speed times time instead of moving `4x` too far (`200 Hz` waits until 5 real SystemCore runs prove `p99 < 4.0 ms`).
* **🎯 What to Try Next:** Run `./gradlew test` and `./gradlew renderAuto` to confirm simulated paths match real speeds.

## 2026-11-18 — `v2027.1.1` SystemCore Day-1 Hardening & Control-Law Sync
* **🔧 What Changed:**
  * **WPILib 2027 Alpha-8 & AdvantageKit v27 Parity (`BackTo2026Translator.java`):** Fixed 19 API translation rules across `org.wpilib.fields.Fields`/`Field`, `org.wpilib.driverstation.*`, `RobotState`/`MatchState`/`DriverStationErrors`, `CommandGamepad`, `SwerveModuleVelocity`/`Velocities`, `CANPort.CAN_S*`, `LoggedNetworkChooser.add(...)`, `Timer.getTimestamp()`, and `Rotation2d.kZero`/`kPi`, guarded by strict `Preferences` hygiene checks.
  * **Real Hardware Protocol & Field Coordinates (`BatteryIO.java`, `FieldPositions.java`, `SafeAutoBuilder.java`, `RobotIdentity.java`):** Updated PWF `ROB-70001` BFG CAN decoding (`Mfg ID 11`, little-endian `0x000`/`0x004`/`0x01C`/`0x03C`/`0x040`), fixed field width (`8.069 m`), preserved `"LocalOrigin"` on shop `.path` templates while converting `Wall/Blue` paths to `CENTER_RED_2027`, and added `/sys/firmware/devicetree/base/serial-number` + `robot-identity.txt` identity fallbacks.
  * **CAN Bus, Control-Law & Vision Hardening (`PhoenixUtil.java`, `ModuleIOTalonFX.java`, `Module.java`, `Vision.java`, `Robot.java`):** Added `3.0 s` `CanConfigBudget` (`50 ms` call cap), `ParentDevice.optimizeBusUtilizationForAll(...)`, `FusedCANcoder` with CAN FD/Pro fallback + `0.3°` steer brake deadband, `MAIN_THREAD_RT_PRIORITY = 1`, AdvantageKit `REPLAY` CAN-refresh skip, and quadratic `0.01*d^2/N^2` + `1.6 rad/s` `0.3 s` yaw-rate / `5°` tilt vision gates (`photonlib` `v2026.3.4`, `AdvantageKit` `26.0.2`).

## 2026-11-03 — Initial `v2027.1.0` Pre-Kickoff Baseline: Shared Core Engine, 3D Autonomous Lab & Student Exercise Kit
* **🔧 What's Included:**
  * **Shared Core Engine (`frc.lib.*`):** 250 Hz CTRE Phoenix 6 swerve drivetrain (`Drive`, `ModuleIOTalonFX`, `ModuleIOSim`), full-queue AprilTag vision (`Vision`, `VisionIOLimelightSystemCore`, `VisionIOPhotonVision`, `VisionIOSim`), generic `PositionMechanism` & `VelocityMechanism` subsystems, `VirtualGeofence` arena protection, `FaultSupervisor`, `BatteryIO` (`Playing With Fusion BFG ROB-70001` CAN monitor), and `FluxFig` CSV configuration (`libs/fluxfig-1.0.0.jar`).
  * **Student 3D Autonomous Lab (`StudentAutoRoutines.java` & `./gradlew renderAuto`):** Empty `STUDENT` starter (`createStudentDefaultAuto`) with inline cheat sheets for **Track A (Fixed Code Moves)** (`driveRelative`, `driveTimedVelocity`, `waitLoopSeconds`) and **Track B (PathPlanner `.path` Moves)** (`resetPoseToPathStart`, `followPathCommand`), rendering an interactive 3D browser viewer (`build/auto-sim/student-auto.html`) and MP4 video (`build/auto-sim/student-auto.mp4`).
  * **4-Level Progressive Student Exercise Kit (`StudentExercises.java` & `./gradlew checkExercises`):** Self-graded JUnit 5 exercises covering `FluxFig` hardware safety limits, `Superstructure` crossbar keep-out interlocks, swerve heading alignment, and 15-second autonomous routines.
* **🎯 What to Try First:**
  * Run `./gradlew renderAuto -Pauto=list` or `./gradlew renderAuto -Pauto="Fixed Code Moves"` and open `build/auto-sim/student-auto.html` in your browser!
  * Run `./gradlew checkExercises` to test your solutions in [`src/main/java/frc/robot/exercises/StudentExercises.java`](src/main/java/frc/robot/exercises/StudentExercises.java).
