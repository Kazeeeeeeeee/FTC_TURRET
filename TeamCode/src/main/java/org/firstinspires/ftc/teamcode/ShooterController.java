package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/**
 * Module 2: Dynamic Shooter Power & Angular Velocity Controller.
 *
 * <p>Automatically computes and commands the optimal shooter motor power (12V battery-voltage
 * compensated) OR closed-loop angular velocity (encoder ticks/sec) based on:
 * <ol>
 *     <li>{@link MecanumDrive} parameters ({@code inPerTick}, {@code lateralInPerTick}, {@code trackWidthTicks},
 *         and {@code voltageSensor}) and {@link PinpointLocalizer} measurements.</li>
 *     <li>Robot field coordinates {@code (x, y)} relative to the active target basket (default Red Basket 1
 *         at {@code (60, 84)} with sample entry height {@code 56 in}).</li>
 *     <li>Robot velocity {@code (vx, vy, angVel)} for moving-shot ("shoot-on-the-move") time-of-flight
 *         distance and lead-angle compensation.</li>
 *     <li>Current shooter/robot aiming alignment relative to the velocity-compensated target vector.</li>
 * </ol>
 */
@Config
public final class ShooterController {

    /** Standard gravitational acceleration in inches/sec^2 (9.80665 m/s^2). */
    public static final double GRAVITY_IN_PER_SEC2 = 386.08858;

    /** Predefined constant for Red Basket 1: (60, 84) facing 180°. */
    public static final Vector2d RED_BASKET_1 = new Vector2d(60.0, 84.0);

    /** Predefined constant for Red Basket 2: (84, 84) facing 0°. */
    public static final Vector2d RED_BASKET_2 = new Vector2d(84.0, 84.0);

    /** Recommended mid-range target coordinate to drive to during tuning: (17, 116.5) -> 53.90 in to Red Basket 1. */
    public static final Vector2d MID_TUNING_TARGET_POS = new Vector2d(17.0, 116.5);

    /** Recommended near-range target coordinate to drive to during tuning: (36, 102) -> 30.00 in to Red Basket 1. */
    public static final Vector2d NEAR_TUNING_TARGET_POS = new Vector2d(36.0, 102.0);

    /** Recommended far-range target coordinate to drive to during tuning: (12, 20) -> 80.00 in to Red Basket 1. */
    public static final Vector2d FAR_TUNING_TARGET_POS = new Vector2d(12.0, 20.0);

    /**
     * Tunable parameters exposed to FTC Dashboard under "ShooterController".
     */
    public static class Params {
        // 0. Robot Aiming Mode Selector (MANUALLY CHANGE THIS SINGLE VARIABLE FOR ROBOT V1 vs ROBOT V2):
        //    false = Fixed-angle shooter -> uses Module 1 (AimingController: rotates 4-wheel robot chassis)
        //    true  = Moving turret       -> uses Module 1.1 (TurretAimingController: adjusts turret motor position)
        public boolean useMovingTurret = false;

        // 1. Shooter hardware configuration
        public String shooterMotorName = "shooterMotor";
        public DcMotorSimple.Direction shooterMotorDirection = DcMotorSimple.Direction.FORWARD;

        // Optional second flywheel motor (leave empty "" if using a single shooter motor)
        public String secondShooterMotorName = "";
        public DcMotorSimple.Direction secondShooterMotorDirection = DcMotorSimple.Direction.REVERSE;

        // 2. Control mode:
        //    false = 12V Voltage-Compensated Power mode [0.0, 1.0] (works with or without a shooter encoder)
        //    true  = Closed-Loop Angular Velocity mode in ticks/sec (requires shooter encoder + ShooterMaxVelocityTuner)
        public boolean useVelocityControl = false;
        public double nominalBatteryVoltage = 12.0;
        public double maxShooterPower = 1.0;

        // Shooter encoder & velocity PIDF parameters (used when useVelocityControl = true)
        public double maxShooterTicksPerSec = 2800.0; // Measure using ShooterMaxVelocityTuner
        public double shooterTicksPerRev = 28.0;      // Encoder ticks per flywheel revolution (for rad/s & RPM telemetry)
        public double customVelocityP = -1.0;         // <= 0 auto-calculates P = 0.1 * F from maxShooterTicksPerSec
        public double customVelocityI = 0.0;
        public double customVelocityD = 0.0;
        public double velocityToleranceTicksPerSec = 60.0;

        // 3. Basket & shooter 3D geometry (inches and degrees)
        public double defaultTargetX = 60.0;
        public double defaultTargetY = 84.0;
        public double basketEntryHeightInches = 56.0; // Measured effective entry height of risen basket
        public double shooterExitHeightInches = 14.0; // Height of sample exit point above floor (update when measured)
        public double shooterLaunchAngleDeg = 60.0;   // Fixed elevation angle of shooter above horizontal (update when measured)

        // Optional horizontal offset of shooter exit from robot midpoint (robot frame: +X forward, +Y left)
        public double shooterOffsetXInches = 0.0;
        public double shooterOffsetYInches = 0.0;
        public double shooterHeadingOffsetDeg = 0.0;

        // 4. Empirical Distance Calibration Anchors (all distances in inches to basket center):
        //    - Mid Reference Point: (17.0, 116.5) -> Red Basket 1 (60, 84) => d = 53.90037 in (ShooterMidRangeTuner)
        //    - Near Point:          (36.0, 102.0) -> Red Basket 1 (60, 84) => d = 30.00000 in (ShooterNearRangeTuner)
        //    - Far Point:           (12.0,  20.0) -> Red Basket 1 (60, 84) => d = 80.00000 in (ShooterFarRangeTuner)
        public double midRefDistanceInches = 53.900371;
        public double midRefShotOutput = 0.65; // Set from ShooterMidRangeTuner (power [0..1] or velocity ticks/s)

        public double nearRefDistanceInches = 30.0;
        public double nearShotOutput = -1.0;   // <= 0 uses 3D ballistic scaling from midRefShotOutput; set > 0 after ShooterNearRangeTuner

        public double farRefDistanceInches = 80.0;
        public double farShotOutput = -1.0;    // <= 0 uses 3D ballistic scaling from midRefShotOutput; set > 0 after ShooterFarRangeTuner

        // 5. Moving-shot compensation & firing readiness gates
        public double movingShotLeadGain = 1.0; // 1.0 = full robot velocity compensation; 0.0 = static distance only
        public double aimToleranceDeg = 2.0;
        public double maxAllowedRobotSpeedInPerSec = 50.0;
        public double minShootingDistanceInches = 22.0;
        public double maxShootingDistanceInches = 120.0;
    }

    public static Params PARAMS = new Params();

    // Cached PIDF parameters so we never flood the REV Lynx bus on every loop iteration
    private static double lastAppliedMaxTicksPerSec = -1.0;
    private static double lastAppliedVelP = -1.0;
    private static double lastAppliedVelI = -1.0;
    private static double lastAppliedVelD = -1.0;

    /**
     * Hardware handle for the shooter subsystem (and future intake/sample-pushing actuators).
     */
    public static final class ShooterHardware {
        public final DcMotorEx primaryMotor;
        public final DcMotorEx secondaryMotor; // null if single-motor shooter
        private final HardwareMap hardwareMap;

        // Initialized automatically when PARAMS.useMovingTurret == true
        private DcMotorEx turretMotor = null;
        private boolean turretLookupFailed = false;

        // Future intake / sample-feeder hardware references will be added here once specified
        private boolean feedingActive = false;

        public ShooterHardware(HardwareMap hardwareMap, DcMotorEx primaryMotor, DcMotorEx secondaryMotor) {
            this.hardwareMap = hardwareMap;
            this.primaryMotor = primaryMotor;
            this.secondaryMotor = secondaryMotor;
        }

        public boolean isFeedingActive() {
            return feedingActive;
        }

        public DcMotorEx getTurretMotor() {
            return turretMotor;
        }

        /**
         * Lazily initializes the Module 1.1 turret motor only when {@code PARAMS.useMovingTurret == true}.
         * Returns {@code null} safely (without crashing the OpMode) if the turret motor is not configured yet.
         */
        public DcMotorEx getOrInitTurretMotor() {
            if (!PARAMS.useMovingTurret) {
                return null;
            }
            if (turretMotor != null) {
                return turretMotor;
            }
            if (turretLookupFailed || hardwareMap == null) {
                return null;
            }
            try {
                turretMotor = TurretAimingController.initTurretMotor(hardwareMap);
                if (!isTurretAnglePerTickValid()) {
                    TurretAimingController.stopTurret(turretMotor);
                }
                return turretMotor;
            } catch (Exception e) {
                turretLookupFailed = true;
                return null;
            }
        }
    }

    /**
     * Unified driving + aiming status returned to Module 2 tuning OpModes regardless of whether
     * Module 1 (Fixed Shooter) or Module 1.1 (Moving Turret) is selected in {@link Params#useMovingTurret}.
     */
    public static final class TuningDriveAndAimStatus {
        public final boolean usingMovingTurret;
        public final boolean autoAimEnabled;
        public final Pose2d currentPose;
        public final double distanceInches;
        public final double aimingErrorDeg;
        public final boolean isAligned;
        public final String driveModeLabel;
        public final String aimingDetail;
        public final String warningMessage; // Non-null when Module 1.1 is selected without a valid anglePerTick

        public TuningDriveAndAimStatus(
                boolean usingMovingTurret,
                boolean autoAimEnabled,
                Pose2d currentPose,
                double distanceInches,
                double aimingErrorDeg,
                boolean isAligned,
                String driveModeLabel,
                String aimingDetail,
                String warningMessage) {
            this.usingMovingTurret = usingMovingTurret;
            this.autoAimEnabled = autoAimEnabled;
            this.currentPose = currentPose;
            this.distanceInches = distanceInches;
            this.aimingErrorDeg = aimingErrorDeg;
            this.isAligned = isAligned;
            this.driveModeLabel = driveModeLabel;
            this.aimingDetail = aimingDetail;
            this.warningMessage = warningMessage;
        }

        public double getRobotHeadingDeg() {
            return Math.toDegrees(currentPose.heading.toDouble());
        }

        public boolean hasWarning() {
            return warningMessage != null && !warningMessage.isEmpty();
        }
    }

    /**
     * Complete diagnostic & control snapshot returned every loop by {@link ShooterController}.
     */
    public static final class ShooterStatus {
        public final Pose2d robotPose;
        public final Vector2d robotFieldVelocityInPerSec;
        public final Vector2d targetBasket;
        public final double staticDistanceInches;
        public final double effectiveDistanceInches;
        public final double estimatedFlightTimeSec;
        public final double idealBallExitSpeedInPerSec;
        public final double compensatedTargetHeadingRad;
        public final double currentShooterHeadingRad;
        public final double aimingErrorRad;
        public final boolean velocityControlMode;
        public final double targetOutput;           // Nominal 12V power [0..1] OR target velocity (ticks/sec)
        public final double appliedCommand;         // Voltage-compensated power [0..1] OR commanded ticks/sec
        public final double measuredTicksPerSec;
        public final double measuredAngularVelRadPerSec;
        public final double measuredRpm;
        public final double batteryVoltage;
        public final boolean isWithinDistanceRange;
        public final boolean isAimAligned;
        public final boolean isShooterAtSpeed;
        public final boolean isReadyToShoot;

        public ShooterStatus(
                Pose2d robotPose,
                Vector2d robotFieldVelocityInPerSec,
                Vector2d targetBasket,
                double staticDistanceInches,
                double effectiveDistanceInches,
                double estimatedFlightTimeSec,
                double idealBallExitSpeedInPerSec,
                double compensatedTargetHeadingRad,
                double currentShooterHeadingRad,
                double aimingErrorRad,
                boolean velocityControlMode,
                double targetOutput,
                double appliedCommand,
                double measuredTicksPerSec,
                double measuredAngularVelRadPerSec,
                double measuredRpm,
                double batteryVoltage,
                boolean isWithinDistanceRange,
                boolean isAimAligned,
                boolean isShooterAtSpeed,
                boolean isReadyToShoot) {
            this.robotPose = robotPose;
            this.robotFieldVelocityInPerSec = robotFieldVelocityInPerSec;
            this.targetBasket = targetBasket;
            this.staticDistanceInches = staticDistanceInches;
            this.effectiveDistanceInches = effectiveDistanceInches;
            this.estimatedFlightTimeSec = estimatedFlightTimeSec;
            this.idealBallExitSpeedInPerSec = idealBallExitSpeedInPerSec;
            this.compensatedTargetHeadingRad = compensatedTargetHeadingRad;
            this.currentShooterHeadingRad = currentShooterHeadingRad;
            this.aimingErrorRad = aimingErrorRad;
            this.velocityControlMode = velocityControlMode;
            this.targetOutput = targetOutput;
            this.appliedCommand = appliedCommand;
            this.measuredTicksPerSec = measuredTicksPerSec;
            this.measuredAngularVelRadPerSec = measuredAngularVelRadPerSec;
            this.measuredRpm = measuredRpm;
            this.batteryVoltage = batteryVoltage;
            this.isWithinDistanceRange = isWithinDistanceRange;
            this.isAimAligned = isAimAligned;
            this.isShooterAtSpeed = isShooterAtSpeed;
            this.isReadyToShoot = isReadyToShoot;
        }

        public double getCompensatedTargetHeadingDeg() {
            return Math.toDegrees(compensatedTargetHeadingRad);
        }

        public double getAimingErrorDeg() {
            return Math.toDegrees(aimingErrorRad);
        }
    }

    private ShooterController() {
        // Utility function module; prevent instantiation
    }

    /**
     * Returns the robot starting pose from the active aiming module selected by {@link Params#useMovingTurret}.
     */
    public static Pose2d getStartingPose() {
        return PARAMS.useMovingTurret
                ? TurretAimingController.getStartingPose()
                : AimingController.getStartingPose();
    }

    /**
     * Checks whether Module 1.1's {@code anglePerTick} parameter has been calibrated to a non-zero,
     * finite value (and is no longer 0 or at the uncalibrated {@code 360.0 / 1.0} placeholder).
     */
    public static boolean isTurretAnglePerTickValid() {
        double apt = TurretAimingController.getEffectiveAnglePerTick();
        return Double.isFinite(apt) && Math.abs(apt) > 1e-6 && Math.abs(apt) < 100.0;
    }

    /**
     * Returns a user-facing telemetry warning string if {@code PARAMS.useMovingTurret == true} (Module 1.1)
     * while {@code anglePerTick} is still 0/empty/uncalibrated (or if the turret motor is missing from config);
     * returns {@code null} when properly configured.
     */
    public static String getAimingConfigurationWarning(ShooterHardware shooter) {
        if (!PARAMS.useMovingTurret) {
            return null;
        }
        if (!isTurretAnglePerTickValid()) {
            return "WARNING: Module 1.1 anglePerTick is 0 or uncalibrated! Please run TurretAnglePerTickTest to get anglePerTick first.";
        }
        if (shooter != null && shooter.getOrInitTurretMotor() == null) {
            return "WARNING: Module 1.1 turret motor '" + TurretAimingController.PARAMS.turretMotorName
                    + "' not found in Robot Controller hardware config!";
        }
        return null;
    }

    /**
     * Returns a short human-readable label describing the aiming module selected in {@link Params#useMovingTurret}.
     */
    public static String getSelectedAimingModuleName() {
        return PARAMS.useMovingTurret
                ? "MODULE 1.1 (Moving Turret - TurretAimingController)"
                : "MODULE 1 (Fixed Shooter - AimingController)";
    }

    /**
     * Initializes the shooter motor(s) (plus the Module 1.1 turret motor if {@code PARAMS.useMovingTurret == true},
     * and future sample-feeding intake hardware).
     *
     * <p>Uses {@link DcMotor.ZeroPowerBehavior#FLOAT} so high-inertia shooter flywheels coast down
     * safely without regenerative braking current spikes.
     */
    public static ShooterHardware initShooter(HardwareMap hardwareMap) {
        DcMotorEx primary = hardwareMap.get(DcMotorEx.class, PARAMS.shooterMotorName);
        configureFlywheelMotor(primary, PARAMS.shooterMotorDirection);

        DcMotorEx secondary = null;
        if (PARAMS.secondShooterMotorName != null && !PARAMS.secondShooterMotorName.trim().isEmpty()) {
            secondary = hardwareMap.get(DcMotorEx.class, PARAMS.secondShooterMotorName.trim());
            configureFlywheelMotor(secondary, PARAMS.secondShooterMotorDirection);
        }

        lastAppliedMaxTicksPerSec = -1.0;
        lastAppliedVelP = -1.0;
        lastAppliedVelI = -1.0;
        lastAppliedVelD = -1.0;

        if (PARAMS.useVelocityControl) {
            applyVelocityPidfIfChanged(primary, secondary);
        }

        ShooterHardware hardware = new ShooterHardware(hardwareMap, primary, secondary);
        if (PARAMS.useMovingTurret) {
            hardware.getOrInitTurretMotor();
        }

        // TODO: Initialize intake motor(s) / sample-pusher servo(s) here once intake hardware details are provided.

        return hardware;
    }

    /**
     * Standalone one-call Module 2 function: updates {@link MecanumDrive} localization/velocity and
     * automatically adjusts shooter power or angular velocity for Red Basket 1 (60, 84).
     */
    public static ShooterStatus autoUpdateShooterDefaultBasket(
            MecanumDrive drive,
            ShooterHardware shooter) {
        return autoUpdateShooterForBasket(
                drive,
                shooter,
                new Vector2d(PARAMS.defaultTargetX, PARAMS.defaultTargetY)
        );
    }

    /**
     * Standalone one-call Module 2 function for any target basket {@code (targetX, targetY)}.
     */
    public static ShooterStatus autoUpdateShooterForBasket(
            MecanumDrive drive,
            ShooterHardware shooter,
            Vector2d targetBasket) {
        PoseVelocity2d robotVel = drive.updatePoseEstimate();
        Pose2d robotPose = drive.localizer.getPose();

        double shooterFieldHeadingRad;
        if (PARAMS.useMovingTurret) {
            DcMotorEx turret = (shooter != null) ? shooter.getOrInitTurretMotor() : null;
            if (turret != null && isTurretAnglePerTickValid()) {
                double currentFromHomeCwDeg =
                        turret.getCurrentPosition() * TurretAimingController.getEffectiveAnglePerTick();
                double totalTurretCwDeg =
                        currentFromHomeCwDeg + TurretAimingController.PARAMS.initialTurretOffsetCwDeg;
                shooterFieldHeadingRad = wrapAngleRadians(
                        robotPose.heading.toDouble() - Math.toRadians(totalTurretCwDeg)
                );
            } else {
                shooterFieldHeadingRad = robotPose.heading.toDouble();
            }
        } else {
            shooterFieldHeadingRad = wrapAngleRadians(
                    robotPose.heading.toDouble() + Math.toRadians(PARAMS.shooterHeadingOffsetDeg)
            );
        }

        return computeAndApplyShooter(
                drive,
                robotPose,
                robotVel,
                shooterFieldHeadingRad,
                shooter,
                targetBasket
        );
    }

    /**
     * Combined integration helper with Module 1 ({@link AimingController}): uses the pose &amp; aiming
     * status already updated on the current loop (zero duplicate Pinpoint I2C reads).
     */
    public static ShooterStatus updateShooterWithAiming(
            MecanumDrive drive,
            AimingController.AimingStatus aimingStatus,
            ShooterHardware shooter) {
        Pose2d pose = aimingStatus.currentPose;
        PoseVelocity2d robotVel = readCachedRobotVelocity(drive, pose);
        double shooterFieldHeadingRad = wrapAngleRadians(
                aimingStatus.currentHeadingRad + Math.toRadians(PARAMS.shooterHeadingOffsetDeg)
        );
        return computeAndApplyShooter(
                drive,
                pose,
                robotVel,
                shooterFieldHeadingRad,
                shooter,
                aimingStatus.targetBasket
        );
    }

    /**
     * Combined integration helper with Module 1.1 ({@link TurretAimingController}): uses the pose &amp;
     * turret angle already updated on the current loop (zero duplicate Pinpoint I2C reads).
     */
    public static ShooterStatus updateShooterWithTurret(
            MecanumDrive drive,
            TurretAimingController.TurretAimingStatus turretStatus,
            ShooterHardware shooter) {
        Pose2d pose = turretStatus.currentRobotPose;
        PoseVelocity2d robotVel = readCachedRobotVelocity(drive, pose);
        double turretTotalCwDeg = turretStatus.currentTurretFromHomeCwDeg
                + TurretAimingController.PARAMS.initialTurretOffsetCwDeg;
        double shooterFieldHeadingRad = wrapAngleRadians(
                pose.heading.toDouble() - Math.toRadians(turretTotalCwDeg)
        );
        return computeAndApplyShooter(
                drive,
                pose,
                robotVel,
                shooterFieldHeadingRad,
                shooter,
                turretStatus.targetBasket
        );
    }

    /**
     * Core physics + control engine for Module 2.
     *
     * <p>Computes moving-robot velocity compensation, 3D projectile ballistics / empirical curve
     * interpolation, commands the shooter motor(s), and evaluates firing readiness.
     */
    public static ShooterStatus computeAndApplyShooter(
            MecanumDrive drive,
            Pose2d robotPose,
            PoseVelocity2d robotVelocity,
            double currentShooterFieldHeadingRad,
            ShooterHardware shooter,
            Vector2d targetBasket) {
        double rawHeading = robotPose.heading.toDouble();
        double robotHeadingRad = Double.isFinite(rawHeading) ? rawHeading : 0.0;
        double robotX = Double.isFinite(robotPose.position.x) ? robotPose.position.x : AimingController.PARAMS.startX;
        double robotY = Double.isFinite(robotPose.position.y) ? robotPose.position.y : AimingController.PARAMS.startY;

        // 1. Compute shooter exit position on the field
        Vector2d offsetRobot = new Vector2d(PARAMS.shooterOffsetXInches, PARAMS.shooterOffsetYInches);
        Vector2d offsetField = Rotation2d.fromDouble(robotHeadingRad).times(offsetRobot);
        Vector2d shooterPosField = new Vector2d(robotX + offsetField.x, robotY + offsetField.y);

        // 2. Compute shooter exit velocity in the field frame (in/s), including chassis rotation tangential term
        double rVx = Double.isFinite(robotVelocity.linearVel.x) ? robotVelocity.linearVel.x : 0.0;
        double rVy = Double.isFinite(robotVelocity.linearVel.y) ? robotVelocity.linearVel.y : 0.0;
        double rOmega = Double.isFinite(robotVelocity.angVel) ? robotVelocity.angVel : 0.0;

        Vector2d shooterVelRobot = new Vector2d(
                rVx - rOmega * PARAMS.shooterOffsetYInches,
                rVy + rOmega * PARAMS.shooterOffsetXInches
        );
        Vector2d robotFieldVel = Rotation2d.fromDouble(robotHeadingRad).times(shooterVelRobot);
        double robotSpeedInPerSec = Math.hypot(robotFieldVel.x, robotFieldVel.y);

        // 3. Static displacement and 2-step iterative time-of-flight velocity compensation:
        //    d_eff = (p_basket - p_shooter) - v_field * t_flight * movingShotLeadGain
        double staticDx = targetBasket.x - shooterPosField.x;
        double staticDy = targetBasket.y - shooterPosField.y;
        double staticDistanceInches = Math.hypot(staticDx, staticDy);

        double leadGain = Math.max(0.0, PARAMS.movingShotLeadGain);
        double tFlight1 = computeFlightTimeSeconds(staticDistanceInches);
        double effDx1 = staticDx - (robotFieldVel.x * tFlight1 * leadGain);
        double effDy1 = staticDy - (robotFieldVel.y * tFlight1 * leadGain);
        double effDist1 = Math.hypot(effDx1, effDy1);

        double estimatedFlightTimeSec = computeFlightTimeSeconds(effDist1);
        double effDx = staticDx - (robotFieldVel.x * estimatedFlightTimeSec * leadGain);
        double effDy = staticDy - (robotFieldVel.y * estimatedFlightTimeSec * leadGain);
        double effectiveDistanceInches = Math.hypot(effDx, effDy);

        // 4. Compensated target aiming angle & aiming error
        double safeShooterHeadingRad = Double.isFinite(currentShooterFieldHeadingRad)
                ? currentShooterFieldHeadingRad
                : robotHeadingRad;
        double compensatedTargetHeadingRad = (effectiveDistanceInches > 1e-3)
                ? Math.atan2(effDy, effDx)
                : safeShooterHeadingRad;
        double aimingErrorRad = wrapAngleRadians(compensatedTargetHeadingRad - safeShooterHeadingRad);

        // 5. Ideal 3D projectile exit speed & calibrated shooter target output (power or ticks/sec)
        double idealExitSpeedInPerSec = computeIdealBallExitSpeedInPerSec(effectiveDistanceInches);
        double targetOutput = computeTargetShooterOutput(effectiveDistanceInches);

        // 6. Apply command to shooter motor(s) and read live flywheel angular velocity
        double batteryVoltage = readBatteryVoltage(drive);
        double appliedCommand = applyDirectShooterOutput(drive, shooter, targetOutput, batteryVoltage);

        double measuredTicksPerSec = shooter.primaryMotor.getVelocity();
        double safeTicksPerRev = Math.max(1.0, PARAMS.shooterTicksPerRev);
        double measuredRadPerSec = shooter.primaryMotor.getVelocity(AngleUnit.RADIANS);
        double measuredRpm = (measuredTicksPerSec / safeTicksPerRev) * 60.0;

        // 7. Evaluate readiness gates (range, aiming alignment, flywheel speed, chassis speed)
        boolean isPhysicallyReachable = isTrajectoryReachable(effectiveDistanceInches);
        boolean isWithinRange = isPhysicallyReachable
                && effectiveDistanceInches >= PARAMS.minShootingDistanceInches
                && effectiveDistanceInches <= PARAMS.maxShootingDistanceInches;
        boolean isAimAligned = Math.abs(Math.toDegrees(aimingErrorRad)) <= PARAMS.aimToleranceDeg;
        boolean isShooterAtSpeed = PARAMS.useVelocityControl
                ? (Math.abs(measuredTicksPerSec - targetOutput) <= PARAMS.velocityToleranceTicksPerSec)
                : (targetOutput > 0.0);
        boolean isSpeedAllowed = robotSpeedInPerSec <= PARAMS.maxAllowedRobotSpeedInPerSec;

        boolean isReadyToShoot = isWithinRange && isAimAligned && isShooterAtSpeed && isSpeedAllowed;

        return new ShooterStatus(
                robotPose,
                robotFieldVel,
                targetBasket,
                staticDistanceInches,
                effectiveDistanceInches,
                estimatedFlightTimeSec,
                idealExitSpeedInPerSec,
                compensatedTargetHeadingRad,
                safeShooterHeadingRad,
                aimingErrorRad,
                PARAMS.useVelocityControl,
                targetOutput,
                appliedCommand,
                measuredTicksPerSec,
                measuredRadPerSec,
                measuredRpm,
                batteryVoltage,
                isWithinRange,
                isAimAligned,
                isShooterAtSpeed,
                isReadyToShoot
        );
    }

    /**
     * Direct tuning helper used by the Module 2 tuning OpModes: spins the shooter motor(s) continuously
     * at {@code dashboardTargetOutput} (applying 12V voltage compensation in power mode, or
     * {@code setVelocity(ticksPerSec)} in angular velocity mode).
     *
     * @param drive                 Initialized {@link MecanumDrive} (used for battery voltage sensor).
     * @param shooter               Initialized {@link ShooterHardware}.
     * @param dashboardTargetOutput Single tuning variable adjusted in FTC Dashboard.
     * @return Actual command applied to the motor (compensated power or commanded ticks/sec).
     */
    public static double applyDirectTuningOutput(
            MecanumDrive drive,
            ShooterHardware shooter,
            double dashboardTargetOutput) {
        double batteryVoltage = readBatteryVoltage(drive);
        return applyDirectShooterOutput(drive, shooter, dashboardTargetOutput, batteryVoltage);
    }

    /**
     * Mode-aware driving + aiming helper for all Module 2 tuning OpModes.
     *
     * <p>Automatically follows {@link Params#useMovingTurret}:
     * <ul>
     *     <li><b>{@code useMovingTurret == false} (Module 1 — Fixed Shooter)</b>:
     *         Uses {@link AimingController#autoAimDefaultBasket} when {@code autoAimEnabled} is true
     *         (left stick forward = {@code +X}, right = {@code -Y}, automatic chassis rotation), or
     *         Normal Universal-Wheel driving when toggled off.</li>
     *     <li><b>{@code useMovingTurret == true} (Module 1.1 — Moving Turret)</b>:
     *         Always drives the 4 wheels with Normal Universal-Wheel controls. If {@code anglePerTick}
     *         is 0 or uncalibrated, keeps the turret safely stopped and returns a telemetry warning
     *         instructing the user to run {@link TurretAnglePerTickTest} first; otherwise uses
     *         {@link TurretAimingController#autoAimTurretDefaultBasket} when {@code autoAimEnabled} is true.</li>
     * </ul>
     */
    public static TuningDriveAndAimStatus driveForTuning(
            MecanumDrive drive,
            ShooterHardware shooter,
            Gamepad gamepad,
            boolean autoAimEnabled) {
        if (!PARAMS.useMovingTurret) {
            // === MODULE 1: Fixed-Angle Shooter (Chassis Rotation Aiming) ===
            if (autoAimEnabled) {
                AimingController.AimingStatus aim = AimingController.autoAimDefaultBasket(drive, gamepad);
                String detail = String.format("Chassis Target: %.2f° | Err: %.2f°",
                        aim.getTargetHeadingDeg(), aim.getHeadingErrorDeg());
                return new TuningDriveAndAimStatus(
                        false,
                        true,
                        aim.currentPose,
                        aim.distanceInches,
                        aim.getHeadingErrorDeg(),
                        aim.isAligned,
                        "MODULE 1 AUTO-AIM DRIVE (Left Stick: Fwd=+X, Right=-Y)",
                        detail,
                        null
                );
            } else {
                drive.updatePoseEstimate();
                Pose2d pose = drive.localizer.getPose();
                applyNormalUniversalDrivePowers(drive, gamepad);

                double currentHeadingRad = Double.isFinite(pose.heading.toDouble()) ? pose.heading.toDouble() : 0.0;
                double targetHeadingRad = AimingController.calculateTargetHeadingRad(pose, RED_BASKET_1);
                double headingErrorDeg = Math.toDegrees(wrapAngleRadians(targetHeadingRad - currentHeadingRad));
                double distanceIn = Math.hypot(RED_BASKET_1.x - pose.position.x, RED_BASKET_1.y - pose.position.y);
                boolean aligned = Math.abs(headingErrorDeg) <= AimingController.PARAMS.headingToleranceDeg;
                String detail = String.format("Manual Chassis (Target: %.2f° | Err: %.2f°)",
                        Math.toDegrees(targetHeadingRad), headingErrorDeg);

                return new TuningDriveAndAimStatus(
                        false,
                        false,
                        pose,
                        distanceIn,
                        headingErrorDeg,
                        aligned,
                        "NORMAL UNIVERSAL DRIVE (Chassis Auto-Aim OFF)",
                        detail,
                        null
                );
            }
        }

        // === MODULE 1.1: Moving Turret (4 wheels always Normal Universal Drive; Turret Motor aims) ===
        applyNormalUniversalDrivePowers(drive, gamepad);

        String warning = getAimingConfigurationWarning(shooter);
        DcMotorEx turretMotor = (shooter != null) ? shooter.getOrInitTurretMotor() : null;

        if (warning != null || turretMotor == null) {
            // anglePerTick is 0 / empty / uncalibrated (or turret motor missing): do NOT move turret; warn user!
            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            if (turretMotor != null) {
                TurretAimingController.stopTurret(turretMotor);
            }
            double distanceIn = Math.hypot(RED_BASKET_1.x - pose.position.x, RED_BASKET_1.y - pose.position.y);
            return new TuningDriveAndAimStatus(
                    true,
                    autoAimEnabled,
                    pose,
                    distanceIn,
                    0.0,
                    false,
                    "NORMAL UNIVERSAL DRIVE (Turret Halted - Needs anglePerTick)",
                    "TURRET DISABLED: Get anglePerTick via TurretAnglePerTickTest first!",
                    warning
            );
        }

        if (autoAimEnabled) {
            TurretAimingController.TurretAimingStatus turretStatus =
                    TurretAimingController.autoAimTurretDefaultBasket(drive, turretMotor);
            String detail = String.format("Turret CW Cmd: %.2f° | Cur: %.2f° | Err: %.2f° (Ticks: %d/%d)",
                    turretStatus.commandedTurretFromHomeCwDeg,
                    turretStatus.currentTurretFromHomeCwDeg,
                    turretStatus.turretErrorCwDeg,
                    turretStatus.currentTicks,
                    turretStatus.targetTicks);
            return new TuningDriveAndAimStatus(
                    true,
                    true,
                    turretStatus.currentRobotPose,
                    turretStatus.distanceInches,
                    turretStatus.turretErrorCwDeg,
                    turretStatus.isAligned,
                    "NORMAL UNIVERSAL DRIVE + MODULE 1.1 TURRET AUTO-AIM",
                    detail,
                    null
            );
        } else {
            drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            TurretAimingController.stopTurret(turretMotor);

            int curTicks = turretMotor.getCurrentPosition();
            double curCwDeg = curTicks * TurretAimingController.getEffectiveAnglePerTick();
            double distanceIn = Math.hypot(RED_BASKET_1.x - pose.position.x, RED_BASKET_1.y - pose.position.y);
            String detail = String.format("Turret Stopped @ %.2f° CW (%d ticks)", curCwDeg, curTicks);

            return new TuningDriveAndAimStatus(
                    true,
                    false,
                    pose,
                    distanceIn,
                    0.0,
                    false,
                    "NORMAL UNIVERSAL DRIVE (Turret Auto-Aim OFF)",
                    detail,
                    null
            );
        }
    }

    private static void applyNormalUniversalDrivePowers(MecanumDrive drive, Gamepad gamepad) {
        double rx = gamepad.left_stick_x;
        double y  = -gamepad.left_stick_y;
        double x  = gamepad.right_stick_x;

        double theta = Math.atan2(y, x);
        double power = Math.hypot(x, y);

        double sin = Math.sin(theta - Math.PI / 4);
        double cos = Math.cos(theta - Math.PI / 4);
        double max = Math.max(Math.abs(sin), Math.abs(cos));

        double frontLeftPower  = (max == 0) ? rx  : (power * cos / max + rx);
        double frontRightPower = (max == 0) ? -rx : (power * sin / max - rx);
        double backLeftPower   = (max == 0) ? rx  : (power * sin / max + rx);
        double backRightPower  = (max == 0) ? -rx : (power * cos / max - rx);

        if ((power + Math.abs(rx)) > 1.0) {
            double scale = power + Math.abs(rx);
            frontLeftPower  /= scale;
            frontRightPower /= scale;
            backLeftPower   /= scale;
            backRightPower  /= scale;
        }

        drive.leftFront.setPower(frontLeftPower);
        drive.rightFront.setPower(frontRightPower);
        drive.leftBack.setPower(backLeftPower);
        drive.rightBack.setPower(backRightPower);
    }

    /**
     * Sample-pushing intake / feeder trigger hook (called when {@code gamepad1.a} is pressed).
     *
     * <p>Placeholder ready to drive the intake motor and feeding mechanism once the developer
     * specifies the intake motor/servo configuration and pushing sequence.
     *
     * @param shooter       Initialized {@link ShooterHardware}.
     * @param feedRequested True while {@code gamepad1.a} is pressed/active to push samples into the shooter.
     * @return True if the intake feeding state is active.
     */
    public static boolean updateSampleFeed(ShooterHardware shooter, boolean feedRequested) {
        shooter.feedingActive = feedRequested;

        // TODO: Plug in intake motor & sample-pushing mechanism commands here once specified!
        // Example when hardware details are provided:
        //   if (feedRequested) {
        //       shooter.intakeMotor.setPower(1.0);
        //   } else {
        //       shooter.intakeMotor.setPower(0.0);
        //   }

        return shooter.feedingActive;
    }

    /**
     * Safely stops sample feeding and lets the shooter flywheel coast to a stop ({@code FLOAT}).
     */
    public static void stopShooter(ShooterHardware shooter) {
        updateSampleFeed(shooter, false);
        if (shooter.turretMotor != null) {
            TurretAimingController.stopTurret(shooter.turretMotor);
        }
        if (shooter.primaryMotor.getMode() == DcMotor.RunMode.RUN_USING_ENCODER) {
            shooter.primaryMotor.setVelocity(0.0);
            if (shooter.secondaryMotor != null) {
                shooter.secondaryMotor.setVelocity(0.0);
            }
        } else {
            shooter.primaryMotor.setPower(0.0);
            if (shooter.secondaryMotor != null) {
                shooter.secondaryMotor.setPower(0.0);
            }
        }
    }

    /**
     * Computes projectile flight time (seconds) for a fixed launch elevation angle {@code shooterLaunchAngleDeg}
     * from {@code shooterExitHeightInches} to {@code basketEntryHeightInches} (56 in).
     */
    public static double computeFlightTimeSeconds(double distanceInches) {
        double alphaRad = Math.toRadians(Range.clip(PARAMS.shooterLaunchAngleDeg, 15.0, 80.0));
        double deltaH = PARAMS.basketEntryHeightInches - PARAMS.shooterExitHeightInches;
        double tanAlpha = Math.tan(alphaRad);

        // Guard minimum ballistic distance so (d * tan(alpha) - deltaH) is strictly >= 4.0 inches
        double minBallisticDist = Math.max(1.0, (deltaH + 4.0) / tanAlpha);
        double safeDist = Math.max(distanceInches, minBallisticDist);
        double dropFromTangentLine = (safeDist * tanAlpha) - deltaH;

        return Math.sqrt((2.0 * dropFromTangentLine) / GRAVITY_IN_PER_SEC2);
    }

    /**
     * Computes ideal 3D projectile launch speed {@code v0} (inches/sec) required to enter the basket at 56 in height.
     */
    public static double computeIdealBallExitSpeedInPerSec(double distanceInches) {
        double alphaRad = Math.toRadians(Range.clip(PARAMS.shooterLaunchAngleDeg, 15.0, 80.0));
        double flightTimeSec = computeFlightTimeSeconds(distanceInches);
        double safeDist = Math.max(distanceInches, 1.0);
        return safeDist / (Math.cos(alphaRad) * flightTimeSec);
    }

    /**
     * Maps effective distance (inches) to target shooter output (12V nominal power or ticks/sec):
     * <ul>
     *     <li>When only {@code midRefShotOutput} (at 53.90 in, coordinate (17, 116.5)) is tuned,
     *         scales smoothly across all distances via the 3D projectile ballistics speed ratio.</li>
     *     <li>Once {@code nearShotOutput} (30.0 in) and/or {@code farShotOutput} (80.0 in) are tuned (> 0),
     *         interpolates empirically across the tuned anchors (capturing real air drag &amp; wheel slip)
     *         with ballistic scaling at the tails.</li>
     * </ul>
     */
    public static double computeTargetShooterOutput(double effectiveDistanceInches) {
        double d = Math.max(1.0, effectiveDistanceInches);
        double midDist = Math.max(1.0, PARAMS.midRefDistanceInches);
        double midOut = Math.max(0.0, PARAMS.midRefShotOutput);

        boolean hasNear = PARAMS.nearShotOutput > 0.0 && PARAMS.nearRefDistanceInches > 1.0
                && PARAMS.nearRefDistanceInches < midDist;
        boolean hasFar = PARAMS.farShotOutput > 0.0 && PARAMS.farRefDistanceInches > midDist;

        if (hasNear && d <= midDist) {
            double nearDist = PARAMS.nearRefDistanceInches;
            double nearOut = PARAMS.nearShotOutput;
            if (d <= nearDist) {
                return nearOut * (computeIdealBallExitSpeedInPerSec(d) / computeIdealBallExitSpeedInPerSec(nearDist));
            }
            double t = (d - nearDist) / (midDist - nearDist);
            return nearOut + t * (midOut - nearOut);
        }

        if (hasFar && d > midDist) {
            double farDist = PARAMS.farRefDistanceInches;
            double farOut = PARAMS.farShotOutput;
            if (d >= farDist) {
                return farOut * (computeIdealBallExitSpeedInPerSec(d) / computeIdealBallExitSpeedInPerSec(farDist));
            }
            double t = (d - midDist) / (farDist - midDist);
            return midOut + t * (farOut - midOut);
        }

        // Single-point 3D projectile ballistics scaling anchored at (17, 116.5) -> d_mid = 53.90 in
        return midOut * (computeIdealBallExitSpeedInPerSec(d) / computeIdealBallExitSpeedInPerSec(midDist));
    }

    /**
     * Checks whether a fixed-angle projectile at {@code distanceInches} can physically reach {@code basketEntryHeightInches}.
     */
    public static boolean isTrajectoryReachable(double distanceInches) {
        double alphaRad = Math.toRadians(Range.clip(PARAMS.shooterLaunchAngleDeg, 15.0, 80.0));
        double deltaH = PARAMS.basketEntryHeightInches - PARAMS.shooterExitHeightInches;
        return (distanceInches * Math.tan(alphaRad)) > (deltaH + 2.0);
    }

    private static double applyDirectShooterOutput(
            MecanumDrive drive,
            ShooterHardware shooter,
            double targetOutput,
            double batteryVoltage) {
        double cleanTarget = Double.isFinite(targetOutput) ? Math.max(0.0, targetOutput) : 0.0;

        if (PARAMS.useVelocityControl) {
            ensureRunMode(shooter.primaryMotor, DcMotor.RunMode.RUN_USING_ENCODER);
            if (shooter.secondaryMotor != null) {
                ensureRunMode(shooter.secondaryMotor, DcMotor.RunMode.RUN_USING_ENCODER);
            }
            applyVelocityPidfIfChanged(shooter.primaryMotor, shooter.secondaryMotor);

            shooter.primaryMotor.setVelocity(cleanTarget);
            if (shooter.secondaryMotor != null) {
                shooter.secondaryMotor.setVelocity(cleanTarget);
            }
            return cleanTarget;
        } else {
            ensureRunMode(shooter.primaryMotor, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            if (shooter.secondaryMotor != null) {
                ensureRunMode(shooter.secondaryMotor, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }

            // Compensate open-loop power using MecanumDrive's battery voltage sensor
            double safeVoltage = Math.max(8.0, batteryVoltage);
            double voltageScale = PARAMS.nominalBatteryVoltage / safeVoltage;
            double maxPower = Range.clip(PARAMS.maxShooterPower, 0.0, 1.0);
            double compensatedPower = Range.clip(cleanTarget * voltageScale, 0.0, maxPower);

            shooter.primaryMotor.setPower(compensatedPower);
            if (shooter.secondaryMotor != null) {
                shooter.secondaryMotor.setPower(compensatedPower);
            }
            return compensatedPower;
        }
    }

    private static void configureFlywheelMotor(DcMotorEx motor, DcMotorSimple.Direction direction) {
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(PARAMS.useVelocityControl
                ? DcMotor.RunMode.RUN_USING_ENCODER
                : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
    }

    private static void ensureRunMode(DcMotorEx motor, DcMotor.RunMode desiredMode) {
        if (motor.getMode() != desiredMode) {
            motor.setMode(desiredMode);
        }
    }

    private static void applyVelocityPidfIfChanged(DcMotorEx primary, DcMotorEx secondary) {
        if (PARAMS.maxShooterTicksPerSec <= 1.0) {
            return;
        }
        double f = 32767.0 / PARAMS.maxShooterTicksPerSec;
        double p = (PARAMS.customVelocityP > 0.0) ? PARAMS.customVelocityP : (0.1 * f);
        double i = Math.max(0.0, PARAMS.customVelocityI);
        double d = Math.max(0.0, PARAMS.customVelocityD);

        if (Math.abs(PARAMS.maxShooterTicksPerSec - lastAppliedMaxTicksPerSec) > 1e-6
                || Math.abs(p - lastAppliedVelP) > 1e-6
                || Math.abs(i - lastAppliedVelI) > 1e-6
                || Math.abs(d - lastAppliedVelD) > 1e-6) {
            PIDFCoefficients pidf = new PIDFCoefficients(p, i, d, f);
            primary.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            if (secondary != null) {
                secondary.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
            }
            lastAppliedMaxTicksPerSec = PARAMS.maxShooterTicksPerSec;
            lastAppliedVelP = p;
            lastAppliedVelI = i;
            lastAppliedVelD = d;
        }
    }

    private static PoseVelocity2d readCachedRobotVelocity(MecanumDrive drive, Pose2d currentPose) {
        if (drive != null && drive.localizer instanceof PinpointLocalizer) {
            PinpointLocalizer pinpoint = (PinpointLocalizer) drive.localizer;
            double pinpointWorldVx = pinpoint.driver.getVelX(DistanceUnit.INCH);
            double pinpointWorldVy = pinpoint.driver.getVelY(DistanceUnit.INCH);
            double pinpointHeadingRad = pinpoint.driver.getHeading(UnnormalizedAngleUnit.RADIANS);
            double pinpointAngVelRad = pinpoint.driver.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            if (Double.isFinite(pinpointWorldVx)
                    && Double.isFinite(pinpointWorldVy)
                    && Double.isFinite(pinpointHeadingRad)) {
                Vector2d robotLinearVel = Rotation2d.fromDouble(-pinpointHeadingRad)
                        .times(new Vector2d(pinpointWorldVx, pinpointWorldVy));
                double safeAngVel = Double.isFinite(pinpointAngVelRad) ? pinpointAngVelRad : 0.0;
                return new PoseVelocity2d(robotLinearVel, safeAngVel);
            }
        }
        return new PoseVelocity2d(new Vector2d(0.0, 0.0), 0.0);
    }

    private static double readBatteryVoltage(MecanumDrive drive) {
        if (drive != null && drive.voltageSensor != null) {
            double v = drive.voltageSensor.getVoltage();
            if (Double.isFinite(v) && v > 1.0) {
                return v;
            }
        }
        return PARAMS.nominalBatteryVoltage;
    }

    /**
     * Wraps any angle in radians into {@code (-pi, pi]}.
     */
    public static double wrapAngleRadians(double angleRad) {
        double wrapped = Math.IEEEremainder(angleRad, 2.0 * Math.PI);
        if (wrapped <= -Math.PI) {
            wrapped += 2.0 * Math.PI;
        }
        return wrapped;
    }
}
