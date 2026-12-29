# FTC-20827 BioBuzz TeamCode

Team-owned FTC code for BIOBUZZ. The command architecture uses SolversLib's official command system (`org.solverslib:core:0.3.6`, plus `org.solverslib:pedroPathing:0.3.6` for Pedro Pathing 3 commands in autonomous), following its subsystem, command, and `CommandOpMode` lifecycle model.

Compiling proves the code builds. It does not prove deployment, sensor calibration or robot behavior: every item marked "verify on the robot" below still has to be checked on the real robot.

## Source layout

- `teleops/`: `BaseDriveTeleOp` holds the shared hardware, controls and lifecycle; `PedroDriveTeleOp` adds the shared Pedro follower, B/X paths and AUTO handoff; `RobotCentricDrive` and `FieldCentricDrive` are the Driver Station entries.
- `autos/`: `BaseAuto`, shared `Points`, and the Red/Blue Full, Least, Cooperation and Leave routines, plus Blue Shoot 1, Delayed Leave and Cooperation Down Park variants.
- `subsystems/`: hardware ownership. `Drive` (four drive motors), `Shooter`, `Intake`, `Gate`, `Localizer` (OctoQuad heading), `PathFollower` (Pedro follower), plus `GamepadConfig` for the control mapping.
- `commands/`: `DriveCommand`, a plain drivetrain default command (no TeleOp uses it now; both drive through Pedro).
- `pedro/`: `Constants`, the Pedro Pathing 3 follower configuration; `Tuning`, which registers Pedro's AutoTune procedures; `procedures/`, unmodified copies of the four Quickstart procedures this robot needs.
- `utils/`: `Alliance` (field frame, alliance conversion, AprilTag IDs) and `AutoHandoff` (AUTO result for the next TeleOp).
- `tests/`: Driver Station diagnostic OpModes.

## Hardware names

| Device | Hardware map names |
| --- | --- |
| Drive motors | `frontLeft`, `frontRight`, `backLeft`, `backRight` |
| Mechanism motors | `shooterLeft`, `shooterRight`, `preShooter`, `intake` |
| Positional servos | `gate`, `turret`, `splitterLeft`, `splitterRight`, `blocker` |
| OctoQuad MK2 (OctoQuadFTC) | `octoquad` |

The gate servo is an Axon MINI MK2. `Gate` sets its PWM range to 500–2500 µs.

The splitter moves only when both `splitterLeft` and `splitterRight` are configured. Set `Intake.SPLITTER_DEPLOY_POSITION` and `Intake.SPLITTER_RETRACT_POSITION` in Panels for the installed linkage. The defaults are defined in `subsystems/Intake.java`. INIT and STOP command the retracted position. In TeleOp, each Y press toggles between the two positions. AUTO commands deployment on approach to the FLOWER and retraction for parking.

The `blocker` servo deploys to `Blocker.DEPLOY_POSITION` at TeleOp START and the operator then moves it with gamepad 2 right stick Y (`Blocker.MANUAL_POSITION_PER_SECOND`); without gamepad 2 it stays at the deployed position.

The drive motor names and directions live in one place, the constants at the top of `Drive`. `pedro/Constants` reads the same constants, so the TeleOps and the Pedro follower always agree. Positive power on every wheel must roll the robot forward. In the TeleOps, wheel commands use normalized motor power without drive motor encoders. The Pedro follower also sends power directly.

## Drivetrain stages and ownership

Before Pedro follower tuning is complete, use `Drive` with `DriveCommand` for direct manual driving. Its robot-centric constructor needs no localizer. For field-centric driving, also construct `Localizer`, establish its field pose, and use the localizer constructor of `DriveCommand`. The OctoQuad setup and localization still need calibration; this stage does not require Foresight/path-following tuning. Install the command as the drive subsystem's default command in a dedicated `CommandOpMode` or a `BaseDriveTeleOp` subclass. The current `RobotCentricDrive` and `FieldCentricDrive` entries both use Pedro, so they are the later-stage entries rather than ready-made direct-drive entries.

After tuning and verifying Pedro, use its follower for manual drive, path following and localization together. Autonomous wraps it in the `PathFollower` subsystem, whose `periodic()` updates it through the scheduler. `PedroDriveTeleOp` owns the raw follower and updates it explicitly once per running loop. These are intentional lifecycle choices. Never construct `Drive` or standalone `Localizer` alongside a Pedro follower in the same OpMode, because they would claim the same hardware. Do not update the same follower both manually and through subsystem `periodic()`.

At STOP, both drive TeleOps and autonomous routines use `StopActions.runAll` to attempt each listed shutdown step in order. If a step throws a runtime exception, the remaining steps still run. The first exception is rethrown with later failures attached. This also applies to the AUTO end guard.

## Team coding conventions

- Team-owned Java uses four-space indentation, spaces around operators, opening braces on the same line, braces for every conditional body, and multiline methods/getters. Declare each field separately.
- Use complete `Power` and `Velocity` names in team APIs (`getPower()`, `getCommandedVelocity()`, `SHOOT_VELOCITY`); shooter velocity is encoder ticks/s. `hMap` and `hardwareMap` are both acceptable hardware-map parameter names. Prefer `Alliance` for new alliance parameters.
- Keep hardware operations and continuous controllers in subsystems where applicable, compose autonomous behavior with commands, and keep live TeleOp input handling in the shared TeleOp lifecycle. Diagnostic OpModes may use `LinearOpMode` directly.
- Shared mechanism tuning belongs to its subsystem. Uppercase `public static` tuning fields are mutable Panels settings; `final` distinguishes fixed constants. Record units and when a value is read.
- Preserve the official copies in `pedro/procedures/` without applying team formatting or naming changes. Update them from the pinned upstream source described in `Tuning`.

## Controls

Driver uses gamepad 1; the operator controls (turret, blocker, drive frame) use gamepad 2.

| Input | Action |
| --- | --- |
| Left stick | Translate (scaled by `GamepadConfig.DRIVE_LIMIT`) |
| Right stick X | Turn (scaled by `GamepadConfig.TURN_LIMIT`) |
| LB (hold) | Intake |
| LT (hold) | Outtake |
| RB (hold) | Spin up the flywheel with the gate closed; the intake and preshooter run slow to hold balls in |
| RT (hold) | Spin up the flywheel and open the gate to feed at speed |
| Y (press) | Lower or raise Flower (splitter) |
| A (press) | Reset localization to the alliance `Points.RESET` pose (`PedroDriveTeleOp.ENABLE_POSE_RESET`) |
| B (press) | Pedro drives to the SHOOT_1 distance from the current CELL |
| X (press) | Pedro drives to the SHOOT_2 distance from the current CELL |
| Gamepad 2 D-pad down (press) | Toggle between turret auto-aim and manual mode |
| Gamepad 2 D-pad left/right (press) | Auto-aim: trim the aim by ±`TURRET_TRIM_STEP_DEG`. Manual: turn the turret by the same step |
| Gamepad 2 right stick Y | Move the blocker servo |
| Gamepad 2 D-pad up (press) | Switch between field-centric and robot-centric driving in the Field-Centric OpMode and cancel the current path |

Holding RT takes priority over intake and outtake. Once the flywheel reaches the gate-opening speed, the gate opens and the intake feeds balls. If the speed drops below the threshold, the gate closes and feeding pauses until the flywheel recovers. Releasing RT closes the gate, stops the preshooter, and returns intake control to LB and LT. Keep holding RB to keep the flywheel spinning. If LB and LT are both held, LB takes priority.

The `preShooter` motor runs alongside the intake during shooting in TeleOp and AUTO. A missing feeder disables only that motor.

If either `shooterLeft` or `shooterRight` is missing, `Shooter.isAvailable()` and `canOpenGate()` return false. AUTO skips each `shoot(...)` step so the paths can still run, and INIT reports `Shooter hardware missing`. Both TeleOp and AUTO report the missing hardware in telemetry.

Both TeleOp and AUTO set the flywheel target from the robot's distance to the CELL it is aiming at (not the field centre), via `utils/ShotSpeedCalibration`: piecewise linear interpolation between any number of measured `distance-in:ticks/s` pairs in `POINTS`. `POINTS` is empty until the pairs are measured against CELL distance, so the flywheel currently uses the fixed `SHOOT_VELOCITY` (1450). Outside the calibrated range the nearest endpoint is used; a missing pose, fewer than two valid points, or `ENABLED = false` fall back to the fixed `SHOOT_VELOCITY`. TeleOp passes the distance to the selected CELL; AUTO passes the distance from the current pose to `aimTarget` — the target keeps tracking while the flywheel is spun up, including paths from a FLOWER to a shooting point. Target changes within `VELOCITY_RESET_THRESHOLD` (ticks/s) do not reset the PID state. Calibrate the points on the robot in Panels (after a full install or app restart so Panels picks up new fields). With `Shooter.TELEOP_ALWAYS_ON = true` the TeleOp flywheel instead holds the fixed `SHOOT_VELOCITY` for the whole match (no RB/RT spin-up, no distance interpolation); RT still gates feeding.

## Field-Centric and Robot-Centric TeleOps

The turret servo stays released during INIT. From START, AUTO and TeleOp continuously track the alliance CELL using the live odometry pose. In TeleOp, Gamepad 2 D-pad down toggles between auto-aim and manual turret mode; manual mode starts from the turret's current angle. Operator D-pad left/right (±5° per press, clamped to ±70°) trims the aim in auto-aim, to correct a fixed offset on the field, and turns the turret in manual mode. The two values are separate: manual moves do not change the auto-aim trim, which is kept when auto-aim resumes. RB and RT control shooting independently of turret mode. `Turret.CENTER_POSITION` (0.45) is the servo position with the turret facing the robot front. AUTO releases the turret when its end guard trips, and both OpModes release it at STOP.

Use `Aim bearing (deg)` and `Turret angle command (deg)` to compare the target and commanded angles. Both use the robot front as zero; the command stops at ±70°, while the bearing can reach ±180° (straight back). If the turret turns the wrong way, flip `Turret.REVERSED` and re-INIT. To adjust `Turret.DEGREES_PER_SERVO_RANGE` in Panels, multiply the current value by the commanded deflection from the front divided by the measured deflection from the front. If the aim is off by a roughly constant angle, adjust `Turret.CENTER_POSITION`. If the bearing itself looks wrong, check the `Aim target (in)` CELL coordinates in `Points` against the real field.

`MIN_POSITION_STEP` is the servo command deadband (0.002 by default, about 0.72° of turret rotation). Changes smaller than this threshold are skipped to limit motion from odometry noise.

The turret is limited to ±70° from the robot front. When the CELL is outside that range, the turret parks at the nearer limit. Past ±73° the gate stays closed in both TeleOp and AUTO until the CELL is back within ±70°; TeleOp telemetry shows `CELL outside turret range - turn the robot`. This checks only whether the angle is reachable, not whether the servo has finished moving. Manual turret mode stays within the limit, so it does not block the gate. Within `Turret.REAR_HOLD_DEGREES` (20° by default) of straight back, the turret keeps the side it is parked on, so odometry noise cannot swing it between the two limits.

Both run on `PedroDriveTeleOp`: one Pedro follower for manual drive, the B/X paths and the OctoQuad odometry, so the pose, the B/X shooting points, and the AUTO handoff work the same in both, and their settings live in Panels under `PedroDriveTeleOp`. Field-Centric drives relative to the field (below); Robot-Centric drives relative to the robot's facing.

Manual driving and paths use the same field pose as AUTO: inches, with heading in radians and counterclockwise-positive. In Field-Centric, stick-forward drives along the alliance's driver-forward heading from `Alliance.driverForwardHeading()` (RED faces +x, BLUE faces −x), plus `PedroDriveTeleOp.DRIVER_FORWARD_OFFSET_DEG` (default 0°) for practice fields whose driver stations face another way — this works with or without AUTO handoff. The Field-Centric OpMode starts in field-centric mode. Gamepad 2 D-pad up switches between the two modes; Robot-Centric always follows the robot's facing. Pedro manual inputs are forward-positive, left-positive and CCW-positive; the gamepad adapter converts strafe and turn signs explicitly.

Handoff: when an AUTO ended less than 30 s ago, INIT starts from the odometry pose where that AUTO ended, with its alliance (`USE_AUTO_HANDOFF`). The Driver Station shows that pose during INIT. Re-INITing the TeleOp picks it up again. Otherwise, set `START_X_IN`, `START_Y_IN`, `START_HEADING_DEG`, and `START_ON_BLUE` before INIT. During standalone INIT, X selects BLUE and B selects RED; these presses do not launch paths. Keep the robot still during INIT while Pedro initializes the OctoQuad.

Press B for the SHOOT_1 distance or X for the SHOOT_2 distance from the current CELL: the robot drives along its own line to the CELL until it is that many inches away (the SHOOT_1/SHOOT_2 points define the distance, not the destination). Moving a drive stick cancels the path. One Pedro follower handles manual drive, path following, and localization; the standalone `Localizer` subsystem is not constructed in this TeleOp.

## Autonomous base

`BaseAuto` documents the BIOBUZZ Competition Manual TU08 assumptions used by this code. Subclasses pass an `Alliance` and implement `startPose()` and `buildRoutine()`. Current routines read `Points.Red` through `redPose(...)` or `Points.Blue` through `bluePose(...)`. The alternate `pose(x, y, headingDegrees)` helper accepts BLUE-authored coordinates and converts them for the selected alliance; use it only when deliberately following that authoring convention. Avoid converting a field pose twice.

Field frame (a team convention, documented in `utils/Alliance`): inches, origin at the audience-side corner next to the RED alliance area, +x toward the BLUE alliance wall, +y away from the audience, heading 0 along +x and counterclockwise-positive. BLUE owns x > 70.75 (Pedro's field is 141.5 in square, `Alliance.FIELD_SIZE`). RED is the BLUE routine rotated 180 degrees about the field centre, because the field is rotationally symmetric (LOADING ZONES on tiles A5 and F2). Check the frame against a real field before trusting any pose.

What the base does for the rules:

- G304: nothing drives before START; the start pose is re-applied at START in case the robot was nudged. Place the robot on its own side, touching the wall, outside the LOADING ZONE, with 4 POLLEN.
- G402: a pose within `OWN_SIDE_MARGIN_IN` of the centre line shows a warning on the Driver Station.
- G403: everything stops `END_GUARD_SECONDS` before the 30 s mark and again when the OpMode ends.
- LEAVE 3, PARK 5, HIVE TIP 20: `untilSecondsLeft(command, seconds)` interrupts scoring so the final LEAVE / PARK move always gets its time.
- `shoot(feedSeconds)` uses the TeleOp gate/intake condition: it spins up with the gate closed and intake stopped, waits for `canFeed()` (`canOpenGate()` and the CELL within turret range), then starts a `feedSeconds` shooting window. During that window, readiness is checked every loop; a speed drop closes the gate and stops feeding without extending the window. There is no forced-feed timeout. The parking reserve/end guard can interrupt waiting or feeding, and interruption closes the gate and stops intake and shooter.

The current `pedro/Constants` contains populated localizer and Foresight configuration blocks. Treat the source as the current configuration, and verify it against this robot and the tuning procedure below; the presence of numbers does not establish their calibration or validation status.

## Points and autonomous routines

Prefer one set of RED points in `Points.Red`. `Points.Blue` derives each point by rotating the current RED point 180 degrees about (70.75, 70.75): `(141.5 - x, 141.5 - y, heading + 180 degrees)`. Each read resolves the current RED entry, including replacement through Panels. Auto routines resolve points and build paths during INIT, so re-INIT after edits. TeleOp resolves shooting targets when starting each new path. Copy tuned values back into source to retain them across restarts.

Keep independent alliance tuning available when one point needs a different field value. `Points.Point` implements `PoseSource` and converts degrees to a pose without rotating it. To make one BLUE point independent, replace its derived declaration in `Points.Blue` with a `Point` containing BLUE field coordinates; add `@Configurable` to that class and expose the point as `public static Point` if Panels tuning is needed. Continue passing it through `bluePose(...)`, which checks the own-side margin without rotating it. Other BLUE points can remain derived. The BLUE-authored `pose(...)` / `Alliance.fromBlue(...)` workflow remains available for routines intentionally authored that way.

Each alliance has separate Driver Station entries and Panels timing fields for the four shared scoring routes. Edit the Red or Blue entry for timing and its shared class for the path and command order.

| Shared class | Scoring sequence | Park |
| --- | --- | --- |
| `FullAuto` | Preload at SHOOT_1, then both FLOWER loads at SHOOT_2 | STOP_1 |
| `LeastAuto` | Preload at SHOOT_2 with partner waits | STOP_2 |
| `CooperationUpAuto` | Preload and FLOWER_2 at SHOOT_2 | STOP_2 |
| `CooperationDownAuto` | Preload, GARDEN and FLOWER_1 at SHOOT_1 | STOP_1 |

Each `alliancePose(red, blue)` call selects one field pose during INIT. Full keeps fixed RED collection headings (180° for FLOWER_1 and 90° for FLOWER_2), while BLUE reads the waypoint headings.

Both alliances also have Leave entries. BLUE has Shoot 1, Delayed Leave and Cooperation Down Park variants. Route-editor reference files live in `auto-pp-json/`. The Java points and routines determine the paths used at runtime.

Collection uses `Intake.INTAKE_POWER`, loaded transport uses the shared `Intake.INTAKE_SLOW_POWER` via `intakeSlow()`, and shooting feed uses `Intake.SHOOT_INTAKE_POWER`. Keep these parameters in `Intake`, including for Blue Shoot 1. Routine-specific waits, shoot windows and parking reserves stay with the routine. Most scoring routines reserve parking time with `untilSecondsLeft(...)`; `BaseAuto` also stops all mechanisms at its end guard.

## Pedro tuning (AutoTune)

Deploy, connect to the Robot Controller's Wi-Fi and open `http://192.168.43.1:10158`. Run the procedures in this order, pasting each generated block over the matching one in `pedro/Constants` and redeploying before the next step:

1. **Mecanum Tuner**, wheels off the ground. It confirms motor names and directions. The result must equal the constants in `Drive`; if a wheel is wrong, fix it in `Drive`.
2. **OctoQuad Tuner**, pushed by hand with no motor power. Produces `localizerConfig`.
3. **Tests, Odometry Test**. The robot drives itself forward, left and counterclockwise at half power. Do not continue until it passes.
4. **Foresight Tuner**. The robot drives and spins at full power and coasts past its target: clear floor, one person on the Driver Station STOP. Produces `foresightConfig`.
5. **Tests, Hold / Line / Curve**, to check the finished follower.

The generated blocks declare `public static` fields with the same names as the existing ones, so they replace them directly. Keep `c.manualBrakeMode.set(true)` in `drivetrainConfig` and keep the `Drive.*` constants rather than the literal names AutoTune prints.

## Sloth hot reload

[Sloth](https://github.com/Dairy-Foundation/Sloth) `0.3.2` sends only the `org.firstinspires.ftc.teamcode` classes to the robot, in about a second, and applies them when the running OpMode ends.

- First do one normal install (the **TeamCode** run configuration) so the robot has the Sloth runtime.
- After that, run the **deploySloth** run configuration (`.run/deploySloth.run.xml`), or `./gradlew :TeamCode:deploySloth`, for code changes inside TeamCode.
- Do a normal install again after changing a dependency or anything outside TeamCode. Run `./gradlew :TeamCode:removeSlothRemote` first, or add it as a "before launch" Gradle task of the TeamCode run configuration; otherwise the hot-loaded code still on the robot replaces the newly installed code.

Panels `1.0.20` and Pedro tuning `1.0.3` depend on this same Sloth version. Not tried on the robot yet.

## Dependencies

SolversLib `0.3.6`, Pedro Pathing `revhub:3.0.2` and `tuning:1.0.3` (the versions the official Quickstart pins; 3.0.2 fixes the OctoQuad pod offsets being applied to the wrong axes in 3.0.0), FTC SDK `12.0.0`. SolversLib's `pedroPathing:0.3.6` was built against `revhub:3.0.0`; every Pedro method it calls still exists in 3.0.2. `TeamCode/build.gradle` excludes only SolversLib's transitive `org.firstinspires.ftc` SDK artifacts because its strict 11.1 constraints conflict with the application's explicit SDK 12.0 dependencies.

## Reference

- [SolversLib command system](https://docs.seattlesolvers.com/command-base/command-system)
- [SolversLib CommandOpMode](https://docs.seattlesolvers.com/command-base/command-system/robot-and-commandopmode)
- [SolversLib installation](https://docs.seattlesolvers.com/installation)
- [Pedro Pathing 3 constants](https://pedropathing.com/docs/pathing/tuning/constants) and [OctoQuad localizer](https://pedropathing.com/docs/pathing/tuning/localization/octoquad)
- [BIOBUZZ game and season materials](https://ftc-resources.firstinspires.org/ftc/game)
