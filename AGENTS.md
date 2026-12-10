---
description: FTC BioBuzz project context, CAD-verified mechanical constants, Top-Right (0,0) field coordinates, critical invariants, and full history of code/documentation changes.
---

# FTC "BioBuzz" Project Memory & Engineering Guide

This file is automatically loaded by Antigravity IDE/CLI for every conversation in this workspace so the agent has the complete picture of the robot, CAD measurements, coordinate conventions, invariants, and recent modifications.

---

## 1. Project Architecture

- **Season / Concept**: FTC **BioBuzz** fixed forward-facing (`0°`, no turret) variable-speed shooter with **Chassis Heading Lock PID**, **3-Step Iterative Shoot-on-the-Move (SOTM)** virtual-target compensation, **goBILDA Pinpoint Odometry** (via Road Runner v1.0), and live **FTC Dashboard** (`@Config` + `FieldOverlay`) tuning.
- **Core Files (`org.firstinspires.ftc.teamcode`)**:
  - `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/AutoAimShooter.java` — `@Config` shooter/aiming/SOTM/ballistics subsystem and Dashboard `FieldOverlay` renderer.
  - `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/BioBuzzTeleOp.java` — Main TeleOp OpMode (`gamepad2` controls, `MANUAL` Lynx bulk caching, optional Limelight 3A hook, ready-to-shoot rumble).
  - `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/MecanumDrive.java` — Road Runner v1.0 drivetrain wrapper wired to `PinpointLocalizer`.
  - `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PinpointLocalizer.java` — Road Runner `Localizer` using `GoBildaPinpointDriver` (`"pinpoint"`).
  - `README.md` — Traditional Chinese (繁體中文) hardware SOP, tuning guide, and sanity checks.

### Hardware Map (`Robot Configuration`)
- `frontLeft` (`DcMotorEx`, Port 0, `REVERSE`), `frontRight` (`DcMotorEx`, Port 1, `FORWARD`)
- `backLeft` (`DcMotorEx`, Port 2, `REVERSE`), `backRight` (`DcMotorEx`, Port 3, `FORWARD`)
- `shooterMotor` (`DcMotorEx`, `FORWARD`, `FLOAT`, direct-drive 96mm Rhino wheel)
- `pinpoint` (`GoBildaPinpointDriver`, I2C Bus Port 1)
- `limelight` (`Limelight3A`, optional vision hook)

---

## 2. Verified 3D CAD Geometry (`main bot v2.3mf`)

Parsed programmatically from `main bot v2.3mf` (`unit=meter`, converted to inches). **Never** open `.3mf` XML directly in context; always use a temporary streaming Python script (`zipfile` + `iterparse` + `numpy`).

- **Verified Axis Mapping**: `CAD -X = Robot +Forward` (shooter firing & Limelight lens direction), `CAD -Y = Robot +Left`, `CAD +Z = Robot +Up`.
- **Reference Geometry (`macamun 4.5w`, `id=8` × 4 flat cylinders)**:
  - Used **ONLY** to establish Chassis Center `CAD (3.3071, -2.3622) in` (`84.00, -60.00 mm`) and Ground Plane `Z_ground = CAD -2.9921 in` (`-76.00 mm`). Wheelbase `8.50 in (216 mm)`, Trackwidth `11.22 in (285 mm)`.
- **Extracted Constants in `AutoAimShooter.java`**:
  - `SHOOTER_OFFSET_FORWARD_IN = 1.42` (`+36.00 mm`, Turret/Shooter Pivot `Spur gear 220 teeth` `id=29` / `inner ring` `id=50` / `outer ring` `id=18`).
  - `SHOOTER_OFFSET_LEFT_IN = 0.00` (`-0.20 mm`, laterally centered).
  - `ROLLER_RADIUS_IN = 1.89` (`48.00 mm`, `3614 Series Rhino Wheel` 96mm `id=19`; axle at `Fwd = -0.79"`, `Left = +0.32"`, bottom `9.65"`, axle `11.54"`, top `13.43"`).
  - `SHOOTER_RELEASE_HEIGHT_IN = 11.82` (`300.28 mm`, ball center exiting `Part 6` ramp top `11.29"`; clear gap to wheel `2.72"` / `69 mm`; upper shaft `id=25` at `13.55"`).
  - `LAUNCH_ANGLE_DEG = 67.0` (`Part 6` `id=13` main ramp face slope `67.00°` above horizontal).
  - `MIN_SHOOT_DISTANCE_IN = 40.0` (safely above the `37.51"` descending-arc threshold $2\Delta h / \tan 67^\circ$ for $\Delta h = 56.0 - 11.82 = 44.18"$).
  - `X_POD_OFFSET_IN = 1.67` (`+42.40 mm`, `Odo Pod <2>` `id=53,55`, left of center).
  - `Y_POD_OFFSET_IN = 2.46` (`+62.40 mm`, `Odo Pod <1>` `id=53,55`, forward of center).
  - **Limelight 3A (`id=60`, reference)**: `Fwd = -0.39 in (-9.84 mm)`, `Left = -4.24 in (-107.70 mm)`, `H = 16.26 in (413.07 mm)`, `Pitch = +40.00°` upward toward `+Forward`.

---

## 3. Field Coordinate System (Top-Right Origin `(0, 0)`)

- **Bounds**: Top-Right `(0.0, 0.0)` to Bottom-Left `(144.0, 144.0)` (inches).
- **Right-Handed Frame (CCW Positive)**:
  - Left = `+X` (`0.0°`), Down = `+Y` (`+90.0°`), Right = `-X` (`180.0°`), Up = `-Y` (`-90.0°`).
- **Spawn Pose**: `INIT_ROBOT_X = 6.0`, `INIT_ROBOT_Y = 113.8`, `INIT_ROBOT_HEADING_DEG = 0.0` (flush against right wall `X = 0.0`, facing Left `+X`; Road Runner `(-66.0, 41.8, 0.0°)`).
- **Baskets (`BasketTarget`)**:
  - `RED_RIGHT(60.0, 84.0, 56.0, 180.0, true)` (RR `(-12.0, 12.0)`, opening faces Right `-X`)
  - `RED_LEFT(60.0, 60.0, 56.0, 0.0, false)`
  - `BLUE_RIGHT(84.0, 84.0, 56.0, 180.0, false)`
  - `BLUE_LEFT(84.0, 60.0, 56.0, 0.0, false)`
- **Driver Field-Centric View Offset**: `DRIVER_VIEW_HEADING_OFFSET_DEG = -90.0` (driver faces Up = `-Y`).
- **Road Runner Bridge (`[-72, +72]` center-origin)**:
  - `rrToFieldX(x) = x + 72.0`, `rrToFieldY(y) = y + 72.0`
  - `fieldToRrPose(x, y, deg) = Pose2d(x - 72.0, y - 72.0, toRadians(deg))`
- **FTC Dashboard `FieldOverlay` Bridge** (Dashboard canvas origin at center, `+X` = Up, `+Y` = Left):
  - `toDashX(fieldY) = 72.0 - fieldY`
  - `toDashY(fieldX) = fieldX - 72.0`
  - All overlay geometry is computed in field coordinates first, then mapped via `(toDashX(y), toDashY(x))`.
- **Step 4 Safe-Rotation PID Test Pose** (move `+11 in` along `+X` to upper-left corner of pad):
  - Pose: `(17.0, 113.8, 0.0°)` (RR `(-55.0, 41.8, 0.0°)`).
  - Chassis center → `RED_RIGHT`: `52.32 in`, `-34.72°`.
  - Shooter pivot `(18.42, 113.80)` → `RED_RIGHT`: `51.16 in`, `-35.63°` (CW turn `~34.7°–35.6°`).

---

## 4. Strict Engineering Invariants (DO NOT BREAK)

1. **LOCK PushTest Odometry Resolution**: `ODOMETRY_INCHES_PER_TICK = 40.0 / 23919.0` (`0.00167231071 in/tick`). **NEVER** overwrite or recalculate it (or Road Runner `inPerTick`/`lateralInPerTick`) from CAD wheel dimensions.
2. **Drive Wheel CAD Reference Only**: Do not apply wheel-diameter corrections or alter the Mecanum mixing formula, Road Runner `MecanumDrive` kinematics, or Heading PID sign conventions.
3. **Motor & Localizer Wiring**: Keep `MecanumDrive` using `PinpointLocalizer(hardwareMap, AutoAimShooter.ODOMETRY_INCHES_PER_TICK, pose)`, keep `frontLeft`/`backLeft` `REVERSE` and `frontRight`/`backRight` `FORWARD`, and keep `PinpointLocalizer` reading `AutoAimShooter.X_POD_OFFSET_IN` / `Y_POD_OFFSET_IN`.
4. **Flywheel Safety & Performance**: Always switch `shooterMotor` to `RUN_WITHOUT_ENCODER` before `setPower(0.0)` so `ZeroPowerBehavior.FLOAT` coasts instead of actively braking; cache PIDF coefficients so `setVelocityPIDFCoefficients()` is only written when values change; keep `SHOOTER_kF` feedforward (`11.7`) enabled.
5. **Bulk Caching**: Keep `BioBuzzTeleOp` using a cached `List<LynxModule>` in `BulkCachingMode.MANUAL` with a single `clearBulkCache()` call per loop.
6. **README Mermaid Syntax**: Keep ALL Mermaid node labels (`A["..."]`) and edge labels (`-->|"..."|`) wrapped in double quotes for GitHub rendering.

---

## 5. Summary of All Modifications Already Completed

1. **`MecanumDrive.java`**:
   - Replaced uncalibrated `DriveLocalizer` with `PinpointLocalizer(hardwareMap, AutoAimShooter.ODOMETRY_INCHES_PER_TICK, pose)`.
   - Set `frontLeft` & `backLeft` to `REVERSE` and `frontRight` & `backRight` to `FORWARD`.
   - Fixed `setDrivePowers()` normalization to use `Math.abs(power.value())`.
2. **`PinpointLocalizer.java`**:
   - Replaced hardcoded offsets with `AutoAimShooter.X_POD_OFFSET_IN` (`1.67`) and `AutoAimShooter.Y_POD_OFFSET_IN` (`2.46`).
3. **`AutoAimShooter.java`**:
   - Applied all `main bot v2.3mf` CAD constants (`+1.42`, `0.00`, `1.89`, `11.82`, `67.0°`, pods `1.67` / `2.46`).
   - Shifted field origin to Top-Right `(0, 0)` with new spawn `(6.0, 113.8, 0.0°)`, baskets, `DRIVER_VIEW_HEADING_OFFSET_DEG = -90.0`, and Dashboard `toDashX`/`toDashY` overlay transforms.
   - Fixed ballistics & readiness: `MIN_SHOOT_DISTANCE_IN = 40.0`, `VELOCITY_TOLERANCE_TPS = 25.0`, required `targetMotorTps > 0.0` and `activeBasket.isShootable`, used `predShooterX/Y` for entry-sector check, synchronized final `timeOfFlight` after the 3-step SOTM loop, and aligned Mode B LUT (`550–780` / `600–850` TPS) to the 28-TPR direct-drive baseline.
   - Improved Heading PID with analytical target angular velocity (`targetAngularVel - fieldOmega`) so SOTM strafing does not fight tracking.
   - Fixed flywheel control: added `SHOOTER_kF = 11.7` (`kP = 2.0, kI = 0.0, MAX_SHOOTER_TPS = 2800.0`), cached PIDF bus writes, and switched to `RUN_WITHOUT_ENCODER` on spin-down to coast freely.
   - Removed unused imports and dead variables (`dt`, `lastLoopTimeNano`, `prevHeadingErrorRad`, `rawTicksToInches()`).
4. **`BioBuzzTeleOp.java`**:
   - Removed duplicate/unused imports, cached `List<LynxModule>` with `BulkCachingMode.MANUAL`, and documented the `(6.0, 113.8, 0.0°)` spawn/reset pose.
5. **`README.md`**:
   - Updated all tables, setup steps, Limelight 3A CAD pose, Top-Right `(0, 0)` coordinates, Step 4 `+11 in` test pose `(17.0, 113.8, 0.0°)` sanity check (`52.32"` / `-34.72°` center; `51.16"` / `-35.63°` shooter), Step 5 test ranges, and Step 7 `init(hardwareMap, drive)` code example.
6. **"Robot does not move" & `"No voltage sensor"` / `(unparseable) null` investigation**:
   - Drive math path verified correct (stick → mixer → `setPower`).
   - Fixed fatal Run #2 crash in `MecanumDrive`: wrapped `LynxFirmware.throwIfModulesAreOutdated` in non-fatal warning and guarded `voltageSensor` against empty hardware lists; explicitly set `RUN_WITHOUT_ENCODER` on all 4 drive motors.
   - Eliminated Lynx / RS485 / I2C bus saturation & simultaneous 4-motor step-inrush voltage cliff:
     - `AutoAimShooter`: added `DRIVE_SLEW_RATE_PER_SEC = 8.0` (125 ms smooth ramp), Lynx motor-power write deduplication (`0.005` threshold), idle `shooterMotor.getVelocity()` RS485 polling throttled to `5 Hz` (full rate when spinning), `25 Hz` FTC Dashboard packet throttling, and `Double.isFinite` `NaN` guards.
     - `PinpointLocalizer`: capped I2C bulk reads at `200 Hz` (`5 ms`) with exception isolation and `Double.isFinite` guards.
   - `BioBuzzTeleOp`: whole-gamepad selection (`gamepad2` priority, `gamepad1` fallback), live `INIT` + `START` telemetry for battery voltage (`cur / min`), Hub firmware, motor `Wiring` (connection info / port / direction), and `Pinpoint Status`.
   - `LimelightTester`: added `@TeleOp` annotation, `stop()` cleanup, and uses `MecanumDrive.PARAMS` hub orientation.
   - `README.md`: fixed `shooterMotor` port (Control Hub has only Motor Ports 0–3) and added no-motion / `"No voltage sensor"` troubleshooting rows.
