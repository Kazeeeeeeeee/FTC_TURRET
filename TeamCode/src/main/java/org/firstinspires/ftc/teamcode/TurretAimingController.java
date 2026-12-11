package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/**
 * Module 1.1: Rotating Turret Auto-Aiming Controller (Robot Version 2).
 *
 * <p>Unlike {@link AimingController} (which rotates the 4-wheel drivetrain chassis for a fixed shooter),
 * this module leaves the 4 drivetrain wheel motors completely untouched and instead adjusts the target
 * encoder position of the turret motor ({@link DcMotor.RunMode#RUN_TO_POSITION}) so that the turret
 * continuously faces the target basket.
 *
 * <p>Relies on {@link MecanumDrive} (and its {@code MecanumDrive.PARAMS} + {@link PinpointLocalizer})
 * for real-time field localization, paired with the {@code anglePerTick} parameter calibrated in
 * {@link TurretAnglePerTickTest}.
 */
@Config
public final class TurretAimingController {

    /**
     * Tunable parameters exposed to FTC Dashboard under "TurretAimingController".
     */
    public static class Params {
        // Turret motor hardware configuration (inherits defaults from TurretAnglePerTickTest)
        public String turretMotorName = TurretAnglePerTickTest.TURRET_MOTOR_NAME;
        public DcMotorSimple.Direction turretMotorDirection = TurretAnglePerTickTest.TURRET_MOTOR_DIRECTION;

        // Signed clockwise degrees per encoder tick measured via TurretAnglePerTickTest (360° CW turn)
        public double anglePerTick = TurretAnglePerTickTest.anglePerTick;

        // Default target: Red Basket 1 (60, 84, 180°)
        public double defaultTargetX = 60.0;
        public double defaultTargetY = 84.0;

        // Robot center starting pose: (6, 113, 0°)
        public double startX = 6.0;
        public double startY = 113.0;
        public double startHeadingDeg = 0.0;

        // Optional turret pivot offset relative to the robot's midpoint (in inches, robot frame: +X forward, +Y left)
        public double turretPivotOffsetXInches = 0.0;
        public double turretPivotOffsetYInches = 0.0;

        // Clockwise angle (degrees) of the turret at encoder tick = 0 relative to the robot's 0° front (+X).
        // Keep 0.0 when the turret is initialized facing straight out the front of the robot.
        public double initialTurretOffsetCwDeg = 0.0;

        // Safe rotation soft limits (clockwise degrees from the tick = 0 home position) to protect turret wiring
        public double minTurretCwDeg = -180.0;
        public double maxTurretCwDeg = 180.0;

        // Maximum closed-loop motor speed [0.0, 1.0] used by RUN_TO_POSITION
        public double maxTurretPower = 0.8;

        // Optional custom position PIDF P-coefficient override (<= 0 keeps the Control Hub firmware default)
        public double customPositionP = -1.0;

        // Angular tolerance (degrees) within which the turret is considered aligned with the basket
        public double turretToleranceDeg = 1.5;
    }

    public static Params PARAMS = new Params();

    // Tracks last applied custom position P coefficient so we do not flood the Lynx bus every loop
    private static double lastAppliedPositionP = -1.0;

    /** Predefined constant for Red Basket 1: (60, 84) facing 180°. */
    public static final Vector2d RED_BASKET_1 = new Vector2d(60.0, 84.0);

    /** Predefined constant for Red Basket 2: (84, 84) facing 0°. */
    public static final Vector2d RED_BASKET_2 = new Vector2d(84.0, 84.0);

    /**
     * Snapshot of the latest turret aiming calculation for telemetry and downstream modules (Part 1.2 / Part 2).
     */
    public static final class TurretAimingStatus {
        public final Pose2d currentRobotPose;
        public final Vector2d turretWorldPosition;
        public final Vector2d targetBasket;
        public final double distanceInches;
        public final double targetFieldHeadingRad;
        public final double desiredTurretFromHomeCwDeg;
        public final double commandedTurretFromHomeCwDeg;
        public final double currentTurretFromHomeCwDeg;
        public final double turretErrorCwDeg;
        public final int targetTicks;
        public final int currentTicks;
        public final double anglePerTickUsed;
        public final double driveInPerTickUsed;
        public final boolean isWithinSoftLimits;
        public final boolean isCalibrated;
        public final boolean isAligned;

        public TurretAimingStatus(
                Pose2d currentRobotPose,
                Vector2d turretWorldPosition,
                Vector2d targetBasket,
                double distanceInches,
                double targetFieldHeadingRad,
                double desiredTurretFromHomeCwDeg,
                double commandedTurretFromHomeCwDeg,
                double currentTurretFromHomeCwDeg,
                double turretErrorCwDeg,
                int targetTicks,
                int currentTicks,
                double anglePerTickUsed,
                double driveInPerTickUsed,
                boolean isWithinSoftLimits,
                boolean isCalibrated,
                boolean isAligned) {
            this.currentRobotPose = currentRobotPose;
            this.turretWorldPosition = turretWorldPosition;
            this.targetBasket = targetBasket;
            this.distanceInches = distanceInches;
            this.targetFieldHeadingRad = targetFieldHeadingRad;
            this.desiredTurretFromHomeCwDeg = desiredTurretFromHomeCwDeg;
            this.commandedTurretFromHomeCwDeg = commandedTurretFromHomeCwDeg;
            this.currentTurretFromHomeCwDeg = currentTurretFromHomeCwDeg;
            this.turretErrorCwDeg = turretErrorCwDeg;
            this.targetTicks = targetTicks;
            this.currentTicks = currentTicks;
            this.anglePerTickUsed = anglePerTickUsed;
            this.driveInPerTickUsed = driveInPerTickUsed;
            this.isWithinSoftLimits = isWithinSoftLimits;
            this.isCalibrated = isCalibrated;
            this.isAligned = isAligned;
        }

        public double getTargetFieldHeadingDeg() {
            return Math.toDegrees(targetFieldHeadingRad);
        }

        public double getRobotHeadingDeg() {
            return Math.toDegrees(currentRobotPose.heading.toDouble());
        }
    }

    private TurretAimingController() {
        // Utility function module; prevent instantiation
    }

    /**
     * Returns the configured starting pose of the robot: (6, 113, 0°).
     */
    public static Pose2d getStartingPose() {
        return new Pose2d(
                PARAMS.startX,
                PARAMS.startY,
                Math.toRadians(PARAMS.startHeadingDeg)
        );
    }

    /**
     * Initializes and zeroes the turret motor using {@code PARAMS.turretMotorName}.
     *
     * <p>Align the turret to its home angle ({@code PARAMS.initialTurretOffsetCwDeg}, default 0° front)
     * before running OpMode {@code INIT}. Sets {@code targetPosition(0)} prior to entering
     * {@link DcMotor.RunMode#RUN_TO_POSITION} as required by FTC SDK 12.0.
     *
     * @param hardwareMap OpMode {@link HardwareMap}.
     * @return Configured {@link DcMotorEx} ready for closed-loop position control.
     */
    public static DcMotorEx initTurretMotor(HardwareMap hardwareMap) {
        return initTurretMotor(hardwareMap, PARAMS.turretMotorName);
    }

    /**
     * Initializes and zeroes the turret motor with an explicit hardware configuration name.
     *
     * @param hardwareMap OpMode {@link HardwareMap}.
     * @param motorName   Configured name of the turret motor in the Robot Controller configuration.
     * @return Configured {@link DcMotorEx} ready for closed-loop position control.
     */
    public static DcMotorEx initTurretMotor(HardwareMap hardwareMap, String motorName) {
        DcMotorEx turretMotor = hardwareMap.get(DcMotorEx.class, motorName);
        turretMotor.setDirection(PARAMS.turretMotorDirection);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        lastAppliedPositionP = -1.0;
        applyCustomPositionPidIfChanged(turretMotor);

        // FTC SDK 10.2+ / 12.0 requires setTargetPosition() BEFORE setMode(RUN_TO_POSITION)
        turretMotor.setTargetPosition(0);
        turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretMotor.setPower(0.0);
        return turretMotor;
    }

    /**
     * Primary one-call function for Part 1.1: updates {@link MecanumDrive} localization and aims
     * the turret at Red Basket 1 (60, 84, 180°) without altering any drivetrain wheel motor powers.
     *
     * @param drive       Initialized {@link MecanumDrive} instance (uses {@code MecanumDrive.PARAMS}).
     * @param turretMotor Initialized turret {@link DcMotorEx}.
     * @return {@link TurretAimingStatus} snapshot.
     */
    public static TurretAimingStatus autoAimTurretDefaultBasket(
            MecanumDrive drive,
            DcMotorEx turretMotor) {
        return autoAimTurretAtBasket(
                drive,
                turretMotor,
                new Vector2d(PARAMS.defaultTargetX, PARAMS.defaultTargetY)
        );
    }

    /**
     * Updates {@link MecanumDrive} localization and aims the turret at {@code (targetX, targetY)}
     * without altering any drivetrain wheel motor powers.
     */
    public static TurretAimingStatus autoAimTurretAtBasket(
            MecanumDrive drive,
            DcMotorEx turretMotor,
            double targetX,
            double targetY) {
        return autoAimTurretAtBasket(drive, turretMotor, new Vector2d(targetX, targetY));
    }

    /**
     * Updates {@link MecanumDrive} localization and aims the turret at {@code targetBasket}
     * without altering any drivetrain wheel motor powers.
     *
     * @param drive        Initialized {@link MecanumDrive} instance.
     * @param turretMotor  Initialized turret {@link DcMotorEx}.
     * @param targetBasket Target basket coordinate {@code (x, y)} in inches.
     * @return {@link TurretAimingStatus} snapshot.
     */
    public static TurretAimingStatus autoAimTurretAtBasket(
            MecanumDrive drive,
            DcMotorEx turretMotor,
            Vector2d targetBasket) {
        drive.updatePoseEstimate();
        return aimTurretFromPose(drive.localizer.getPose(), turretMotor, targetBasket);
    }

    /**
     * Aims the turret at Red Basket 1 (60, 84) using an already-updated {@code currentRobotPose}.
     *
     * <p>Use this overload if your TeleOp loop has already called {@code drive.updatePoseEstimate()}
     * on the current cycle so Pinpoint is only polled once per loop.
     */
    public static TurretAimingStatus aimTurretDefaultBasketFromPose(
            Pose2d currentRobotPose,
            DcMotorEx turretMotor) {
        return aimTurretFromPose(
                currentRobotPose,
                turretMotor,
                new Vector2d(PARAMS.defaultTargetX, PARAMS.defaultTargetY)
        );
    }

    /**
     * Core turret position controller from a given robot {@link Pose2d} and {@code targetBasket}.
     *
     * <p>Steps performed:
     * <ol>
     *     <li>Computes the turret pivot's field position from {@code currentRobotPose} and optional pivot offsets.</li>
     *     <li>Computes field bearing {@code atan2(targetY - turretY, targetX - turretX)} (CCW positive).</li>
     *     <li>Converts required turret rotation relative to the robot's home orientation into clockwise degrees.</li>
     *     <li>Selects the closest valid turret angle inside {@code [minTurretCwDeg, maxTurretCwDeg]} to prevent cable wrap.</li>
     *     <li>Converts clockwise degrees into motor encoder ticks via {@code anglePerTick} and commands {@code RUN_TO_POSITION}.</li>
     * </ol>
     *
     * @param currentRobotPose Current robot field pose from {@code drive.localizer.getPose()}.
     * @param turretMotor      Turret {@link DcMotorEx}.
     * @param targetBasket     Target basket coordinate {@code (x, y)} in inches.
     * @return {@link TurretAimingStatus} snapshot.
     */
    public static TurretAimingStatus aimTurretFromPose(
            Pose2d currentRobotPose,
            DcMotorEx turretMotor,
            Vector2d targetBasket) {
        double rawHeadingRad = currentRobotPose.heading.toDouble();
        double robotHeadingRad = Double.isFinite(rawHeadingRad) ? rawHeadingRad : 0.0;
        double robotX = Double.isFinite(currentRobotPose.position.x) ? currentRobotPose.position.x : PARAMS.startX;
        double robotY = Double.isFinite(currentRobotPose.position.y) ? currentRobotPose.position.y : PARAMS.startY;

        // 1. Compute turret pivot coordinates on the field
        Vector2d pivotOffsetWorld = Rotation2d.fromDouble(robotHeadingRad).times(
                new Vector2d(PARAMS.turretPivotOffsetXInches, PARAMS.turretPivotOffsetYInches)
        );
        Vector2d turretWorldPos = new Vector2d(robotX + pivotOffsetWorld.x, robotY + pivotOffsetWorld.y);

        // 2. Read current turret ticks and calibrated clockwise anglePerTick
        double effectiveAnglePerTick = getEffectiveAnglePerTick();
        boolean isCalibrated = Double.isFinite(effectiveAnglePerTick)
                && Math.abs(effectiveAnglePerTick) > 1e-6
                && Math.abs(effectiveAnglePerTick) < 100.0;

        int currentTicks = turretMotor.getCurrentPosition();
        double currentFromHomeCwDeg = isCalibrated ? (currentTicks * effectiveAnglePerTick) : 0.0;

        // 3. Compute vector, distance, and target field heading (CCW positive)
        double dx = targetBasket.x - turretWorldPos.x;
        double dy = targetBasket.y - turretWorldPos.y;
        double distanceInches = Math.hypot(dx, dy);

        double targetFieldHeadingRad;
        double desiredFromHomeCwDeg;
        if (distanceInches < 1e-3) {
            targetFieldHeadingRad = robotHeadingRad;
            desiredFromHomeCwDeg = currentFromHomeCwDeg;
        } else {
            targetFieldHeadingRad = Math.atan2(dy, dx);
            // Field/robot headings are CCW-positive; convert relative angle to CW-positive to match 360° CW test
            double relativeToRobotFrontCcwRad = wrapAngleRadians(targetFieldHeadingRad - robotHeadingRad);
            double relativeToRobotFrontCwDeg = -Math.toDegrees(relativeToRobotFrontCcwRad);
            desiredFromHomeCwDeg = wrapAngleDegrees(relativeToRobotFrontCwDeg - PARAMS.initialTurretOffsetCwDeg);
        }

        // 4. Enforce cable-wrap soft limits [minTurretCwDeg, maxTurretCwDeg] choosing the closest valid wrap branch
        double minLimit = Math.min(PARAMS.minTurretCwDeg, PARAMS.maxTurretCwDeg);
        double maxLimit = Math.max(PARAMS.minTurretCwDeg, PARAMS.maxTurretCwDeg);
        SafeAngleSelection selection = selectSafeTurretAngleCwDeg(
                desiredFromHomeCwDeg,
                currentFromHomeCwDeg,
                minLimit,
                maxLimit
        );
        double commandedFromHomeCwDeg = selection.commandedCwDeg;

        // 5. Convert commanded clockwise degrees to encoder ticks and command turret motor position
        int targetTicks = isCalibrated
                ? (int) Math.round(commandedFromHomeCwDeg / effectiveAnglePerTick)
                : currentTicks;

        applyCustomPositionPidIfChanged(turretMotor);
        commandTurretTicks(turretMotor, targetTicks);

        // 6. Evaluate alignment error against the un-clamped desired angle (if within limits)
        double turretErrorCwDeg = commandedFromHomeCwDeg - currentFromHomeCwDeg;
        boolean isAligned = isCalibrated
                && selection.withinSoftLimits
                && Math.abs(turretErrorCwDeg) <= PARAMS.turretToleranceDeg;

        return new TurretAimingStatus(
                currentRobotPose,
                turretWorldPos,
                targetBasket,
                distanceInches,
                targetFieldHeadingRad,
                desiredFromHomeCwDeg,
                commandedFromHomeCwDeg,
                currentFromHomeCwDeg,
                turretErrorCwDeg,
                targetTicks,
                currentTicks,
                effectiveAnglePerTick,
                MecanumDrive.PARAMS.inPerTick,
                selection.withinSoftLimits,
                isCalibrated,
                isAligned
        );
    }

    /**
     * Immediately stops active turret motor movement at its current tick position (power = 0.0, passive BRAKE).
     */
    public static void stopTurret(DcMotorEx turretMotor) {
        int currentTicks = turretMotor.getCurrentPosition();
        turretMotor.setTargetPosition(currentTicks);
        turretMotor.setPower(0.0);
    }

    /**
     * Commands the turret motor back to its 0-tick home position (useful when re-homing the turret).
     */
    public static void holdTurretHome(DcMotorEx turretMotor) {
        applyCustomPositionPidIfChanged(turretMotor);
        commandTurretTicks(turretMotor, 0);
    }

    /**
     * Resolves {@code anglePerTick}: if {@code TurretAimingController.PARAMS.anglePerTick} is still at the
     * uncalibrated placeholder ({@code 360.0}) while {@link TurretAnglePerTickTest#anglePerTick} was updated,
     * automatically uses {@link TurretAnglePerTickTest#anglePerTick}.
     */
    public static double getEffectiveAnglePerTick() {
        if (Math.abs(PARAMS.anglePerTick - 360.0) < 1e-9
                && Math.abs(TurretAnglePerTickTest.anglePerTick - 360.0) >= 1e-9) {
            return TurretAnglePerTickTest.anglePerTick;
        }
        return PARAMS.anglePerTick;
    }

    private static void applyCustomPositionPidIfChanged(DcMotorEx turretMotor) {
        if (PARAMS.customPositionP > 0.0 && Math.abs(PARAMS.customPositionP - lastAppliedPositionP) > 1e-6) {
            turretMotor.setPositionPIDFCoefficients(PARAMS.customPositionP);
            lastAppliedPositionP = PARAMS.customPositionP;
        }
    }

    private static void commandTurretTicks(DcMotorEx turretMotor, int targetTicks) {
        turretMotor.setTargetPosition(targetTicks);
        if (turretMotor.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
            turretMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }
        turretMotor.setPower(Range.clip(Math.abs(PARAMS.maxTurretPower), 0.0, 1.0));
    }

    private static final class SafeAngleSelection {
        final double commandedCwDeg;
        final boolean withinSoftLimits;

        SafeAngleSelection(double commandedCwDeg, boolean withinSoftLimits) {
            this.commandedCwDeg = commandedCwDeg;
            this.withinSoftLimits = withinSoftLimits;
        }
    }

    private static SafeAngleSelection selectSafeTurretAngleCwDeg(
            double desiredWrappedCwDeg,
            double currentFromHomeCwDeg,
            double minCwDeg,
            double maxCwDeg) {
        double[] candidates = new double[]{
                desiredWrappedCwDeg,
                desiredWrappedCwDeg + 360.0,
                desiredWrappedCwDeg - 360.0
        };

        double bestCandidate = Double.NaN;
        double bestDistance = Double.POSITIVE_INFINITY;

        for (double candidate : candidates) {
            if (candidate >= minCwDeg && candidate <= maxCwDeg) {
                double distance = Math.abs(candidate - currentFromHomeCwDeg);
                if (distance < bestDistance) {
                    bestDistance = distance;
                    bestCandidate = candidate;
                }
            }
        }

        if (!Double.isNaN(bestCandidate)) {
            return new SafeAngleSelection(bestCandidate, true);
        }

        // Desired angle lies in a physical dead-zone outside [minCwDeg, maxCwDeg].
        // Clamp to whichever soft-limit boundary has the smaller wrapped angular distance to the target
        // (with 5° hysteresis favoring the turret's current side to prevent chatter across the dead-zone).
        double distToMin = Math.abs(wrapAngleDegrees(minCwDeg - desiredWrappedCwDeg));
        double distToMax = Math.abs(wrapAngleDegrees(maxCwDeg - desiredWrappedCwDeg));
        boolean currentlyCloserToMax =
                Math.abs(maxCwDeg - currentFromHomeCwDeg) < Math.abs(minCwDeg - currentFromHomeCwDeg);
        double biasedDistToMax = currentlyCloserToMax ? (distToMax - 5.0) : distToMax;
        double clamped = (biasedDistToMax <= distToMin) ? maxCwDeg : minCwDeg;
        return new SafeAngleSelection(clamped, false);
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

    /**
     * Wraps any angle in degrees into {@code (-180, 180]}.
     */
    public static double wrapAngleDegrees(double angleDeg) {
        double wrapped = Math.IEEEremainder(angleDeg, 360.0);
        if (wrapped <= -180.0) {
            wrapped += 360.0;
        }
        return wrapped;
    }
}
