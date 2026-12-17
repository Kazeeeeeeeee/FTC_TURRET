package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

/**
 * Module 1: Robot Auto-Rotation & Aiming Controller.
 *
 * <p>Provides easy-to-import functions to rotate the robot chassis toward a target basket
 * while allowing simultaneous field-centric driver translation from the right end of the field
 * (facing 0 degrees toward +X).
 *
 * <p>Field Coordinate Convention:
 * <ul>
 *     <li>Field bounds: (0, 0) to (144, 144) in inches (x = 144 is the Left wall; y = 144 is the Upper wall).</li>
 *     <li>At (0, 0, 0°): Robot faces +X (perpendicularly toward x = 144, the left wall).</li>
 *     <li>At (0, 144, 90°): Robot faces +Y (perpendicularly toward y = 144, the upper wall).</li>
 *     <li>Heading increases counter-clockwise (CCW): atan2(dy, dx) directly yields the field heading.</li>
 *     <li>Driver station perspective (standing behind x = 0 facing 0°):
 *         Left stick forward (-left_stick_y > 0) -> Field +X;
 *         Left stick rightward (+left_stick_x > 0) -> Field -Y.</li>
 * </ul>
 */
@Config
public final class AimingController {

    /**
     * Tunable parameters exposed to FTC Dashboard under "AimingController".
     */
    public static class Params {
        // Default target: Red Basket 1 (60, 84, 180°)
        public double defaultTargetX = 60.0;
        public double defaultTargetY = 84.0;

        // robot center starting pose: (6, 113, 0°)
        public double startX = 6.0;
        public double startY = 113.0;
        public double startHeadingDeg = 0.0;

        // Angle offset (degrees) of the fixed shooter relative to the robot's 0° front (+X).
        // Keep 0.0 if the shooter shoots straight out the front of the robot (where Limelight 3A is mounted).
        public double shooterHeadingOffsetDeg = 0.0;

        // Heading PD + static friction feedforward gains (derived from MecanumDrive.PARAMS & tunable via FTC Dashboard)
        public double kP = 0.95;         // Proportional gain (rad -> normalized angular power)
        public double kD = 0.16;         // Derivative damping gain on robot angular velocity (rad/s)
        public double kS = MecanumDrive.PARAMS.kS / 12.0; // Static friction power derived from MecanumDrive kS (Volts / 12V)
        public double maxTurnPower = 0.85; // Clamp on auto-aim rotational power [0.0, 1.0]

        // Aiming tolerance (degrees) within which the robot is considered "on target"
        public double headingToleranceDeg = 1.5;

        // Translation speed scalar during auto-aiming [0.0, 1.0]
        public double translationScale = 1.0;

        // Gamepad joystick deadband
        public double stickDeadband = 0.05;
    }

    public static Params PARAMS = new Params();

    /** Predefined constant for Red Basket 1: (60, 84) facing 180°. */
    public static final Vector2d RED_BASKET_1 = new Vector2d(60.0, 84.0);

    /** Predefined constant for Red Basket 2: (84, 84) facing 0°. */
    public static final Vector2d RED_BASKET_2 = new Vector2d(84.0, 84.0);

    /**
     * Snapshot of the latest aiming computation for telemetry or shooter gating (Part 2 / Part 3).
     */
    public static final class AimingStatus {
        public final Pose2d currentPose;
        public final Vector2d targetBasket;
        public final double distanceInches;
        public final double targetHeadingRad;
        public final double currentHeadingRad;
        public final double headingErrorRad;
        public final double turnPower;
        public final PoseVelocity2d robotCommand;
        public final boolean isAligned;

        public AimingStatus(
                Pose2d currentPose,
                Vector2d targetBasket,
                double distanceInches,
                double targetHeadingRad,
                double currentHeadingRad,
                double headingErrorRad,
                double turnPower,
                PoseVelocity2d robotCommand,
                boolean isAligned) {
            this.currentPose = currentPose;
            this.targetBasket = targetBasket;
            this.distanceInches = distanceInches;
            this.targetHeadingRad = targetHeadingRad;
            this.currentHeadingRad = currentHeadingRad;
            this.headingErrorRad = headingErrorRad;
            this.turnPower = turnPower;
            this.robotCommand = robotCommand;
            this.isAligned = isAligned;
        }

        public double getTargetHeadingDeg() {
            return Math.toDegrees(targetHeadingRad);
        }

        public double getCurrentHeadingDeg() {
            return Math.toDegrees(currentHeadingRad);
        }

        public double getHeadingErrorDeg() {
            return Math.toDegrees(headingErrorRad);
        }
    }

    private AimingController() {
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
     * Primary one-call function for Auto-Aiming Red Basket 1 (60, 84, 180°).
     *
     * <p>Updates the robot's Pinpoint pose estimate, translates the driver's left stick into
     * field-centric (+X forward, -Y rightward) movement, computes the rotational power required
     * to face Red Basket 1, applies the combined Mecanum drive powers, and returns an
     * {@link AimingStatus} summary.
     *
     * @param drive   Initialized {@link MecanumDrive} instance (using {@link PinpointLocalizer}).
     * @param gamepad Driver gamepad (e.g., {@code gamepad1}).
     * @return {@link AimingStatus} containing pose, distance, heading error, and alignment flag.
     */
    public static AimingStatus autoAimDefaultBasket(MecanumDrive drive, Gamepad gamepad) {
        return autoAimAndDrive(
                drive,
                gamepad,
                new Vector2d(PARAMS.defaultTargetX, PARAMS.defaultTargetY)
        );
    }

    /**
     * Primary one-call function for Auto-Aiming any specified basket coordinate {@code (targetX, targetY)}.
     *
     * <p>Can be called directly by Part 3 (Limelight 3A basket selector) or any TeleOp OpMode.
     *
     * @param drive   Initialized {@link MecanumDrive} instance.
     * @param gamepad Driver gamepad (e.g., {@code gamepad1}).
     * @param targetX Target basket X coordinate in inches.
     * @param targetY Target basket Y coordinate in inches.
     * @return {@link AimingStatus} containing pose, distance, heading error, and alignment flag.
     */
    public static AimingStatus autoAimAndDrive(
            MecanumDrive drive,
            Gamepad gamepad,
            double targetX,
            double targetY) {
        return autoAimAndDrive(drive, gamepad, new Vector2d(targetX, targetY));
    }

    /**
     * Core auto-aiming + field-centric driving function.
     *
     * <p>Steps performed every loop:
     * <ol>
     *     <li>Calls {@code drive.updatePoseEstimate()} to read the latest pose &amp; velocity from Pinpoint.</li>
     *     <li>Maps driver left stick to field velocity: stick forward -> {@code +X}, stick right -> {@code -Y}.</li>
     *     <li>Rotates the field translation vector into the robot's local frame using {@code -currentHeading}.</li>
     *     <li>Computes desired field heading {@code atan2(targetY - robotY, targetX - robotX)} minus {@code shooterHeadingOffset}.</li>
     *     <li>Computes shortest wrapped angular error in {@code (-pi, pi]} and runs PD + friction feedforward control.</li>
     *     <li>Applies properly normalized 4-wheel Mecanum motor powers directly to {@code drive}.</li>
     * </ol>
     *
     * @param drive        Initialized {@link MecanumDrive} instance.
     * @param gamepad      Driver gamepad (reads {@code left_stick_x} and {@code left_stick_y}).
     * @param targetBasket Target basket coordinate {@code (x, y)} in inches.
     * @return {@link AimingStatus} snapshot for telemetry and downstream modules.
     */
    public static AimingStatus autoAimAndDrive(
            MecanumDrive drive,
            Gamepad gamepad,
            Vector2d targetBasket) {
        // 1. Update Pinpoint odometry localization & read current robot-frame velocity
        PoseVelocity2d currentVel = drive.updatePoseEstimate();
        Pose2d currentPose = drive.localizer.getPose();

        // 2. Read gamepad left stick (FTC convention: pushing stick forward gives negative left_stick_y,
        //    pushing stick rightward gives positive left_stick_x).
        //    Player stands behind x = 0 facing 0° (+X):
        //      - Stick forward  -> +X field movement -> fieldVx = -gamepad.left_stick_y
        //      - Stick rightward -> -Y field movement -> fieldVy = -gamepad.left_stick_x
        double rawForward = applyDeadband(-gamepad.left_stick_y, PARAMS.stickDeadband);
        double rawRight = applyDeadband(gamepad.left_stick_x, PARAMS.stickDeadband);

        double fieldVx = rawForward * PARAMS.translationScale;
        double fieldVy = -rawRight * PARAMS.translationScale;

        // 3. Guard against transient NaN readings from I2C odometry and transform field -> robot frame
        double rawHeadingRad = currentPose.heading.toDouble();
        double currentHeadingRad = Double.isFinite(rawHeadingRad) ? rawHeadingRad : 0.0;
        Vector2d fieldTranslation = new Vector2d(fieldVx, fieldVy);
        Vector2d robotTranslation = Rotation2d.fromDouble(-currentHeadingRad).times(fieldTranslation);

        // 4. Compute vector, distance, and target heading to the basket
        double poseX = Double.isFinite(currentPose.position.x) ? currentPose.position.x : PARAMS.startX;
        double poseY = Double.isFinite(currentPose.position.y) ? currentPose.position.y : PARAMS.startY;
        double dx = targetBasket.x - poseX;
        double dy = targetBasket.y - poseY;
        double distanceInches = Math.hypot(dx, dy);

        double targetHeadingRad;
        if (distanceInches < 1e-3) {
            // Avoid atan2(0, 0) jitter if robot center is directly on the target point
            targetHeadingRad = currentHeadingRad;
        } else {
            double angleToBasketRad = Math.atan2(dy, dx);
            targetHeadingRad = wrapAngleRadians(
                    angleToBasketRad - Math.toRadians(PARAMS.shooterHeadingOffsetDeg)
            );
        }

        // 5. Compute shortest signed heading error in (-pi, pi] and rotational power
        double headingErrorRad = wrapAngleRadians(targetHeadingRad - currentHeadingRad);
        double turnPower = computeTurnPower(headingErrorRad, currentVel.angVel);
        boolean isAligned = Math.abs(Math.toDegrees(headingErrorRad)) <= PARAMS.headingToleranceDeg;

        // 6. Command the 4 Mecanum wheels simultaneously with proper 1:1 turn scaling and Math.abs desaturation
        PoseVelocity2d command = new PoseVelocity2d(robotTranslation, turnPower);
        applyMecanumWheelPowers(drive, robotTranslation.x, robotTranslation.y, turnPower);

        return new AimingStatus(
                currentPose,
                targetBasket,
                distanceInches,
                targetHeadingRad,
                currentHeadingRad,
                headingErrorRad,
                turnPower,
                command,
                isAligned
        );
    }

    /**
     * Manual field-centric driving helper (when auto-aim mode is NOT active).
     *
     * <p>Uses the exact same field-centric left-stick mapping (+X forward, -Y rightward) while allowing
     * manual chassis rotation with the right stick ({@code -gamepad.right_stick_x}, CCW positive).
     *
     * @param drive   Initialized {@link MecanumDrive} instance.
     * @param gamepad Driver gamepad.
     * @return Updated robot {@link Pose2d}.
     */
    public static Pose2d manualFieldCentricDrive(MecanumDrive drive, Gamepad gamepad) {
        drive.updatePoseEstimate();
        Pose2d currentPose = drive.localizer.getPose();

        double fieldVx = applyDeadband(-gamepad.left_stick_y, PARAMS.stickDeadband) * PARAMS.translationScale;
        double fieldVy = -applyDeadband(gamepad.left_stick_x, PARAMS.stickDeadband) * PARAMS.translationScale;
        double manualTurn = applyDeadband(-gamepad.right_stick_x, PARAMS.stickDeadband);

        double rawHeadingRad = currentPose.heading.toDouble();
        double currentHeadingRad = Double.isFinite(rawHeadingRad) ? rawHeadingRad : 0.0;
        Vector2d robotTranslation = Rotation2d.fromDouble(-currentHeadingRad)
                .times(new Vector2d(fieldVx, fieldVy));

        applyMecanumWheelPowers(drive, robotTranslation.x, robotTranslation.y, manualTurn);
        return currentPose;
    }

    /**
     * Pure calculation helper: computes target heading (in radians) from {@code robotPose} to {@code targetBasket}.
     */
    public static double calculateTargetHeadingRad(Pose2d robotPose, Vector2d targetBasket) {
        double dx = targetBasket.x - robotPose.position.x;
        double dy = targetBasket.y - robotPose.position.y;
        if (Math.hypot(dx, dy) < 1e-3) {
            return robotPose.heading.toDouble();
        }
        return wrapAngleRadians(
                Math.atan2(dy, dx) - Math.toRadians(PARAMS.shooterHeadingOffsetDeg)
        );
    }

    /**
     * Pure calculation helper: computes PD + static-friction feedforward angular power in {@code [-maxTurnPower, maxTurnPower]}.
     *
     * @param headingErrorRad Signed shortest heading error {@code target - current} in radians.
     * @param currentAngVel   Current robot angular velocity in rad/s (from Pinpoint).
     * @return Normalized angular power (CCW positive).
     */
    public static double computeTurnPower(double headingErrorRad, double currentAngVel) {
        double safeAngVel = Double.isFinite(currentAngVel) ? currentAngVel : 0.0;
        double toleranceRad = Math.toRadians(PARAMS.headingToleranceDeg);
        if (Math.abs(headingErrorRad) <= toleranceRad && Math.abs(safeAngVel) < Math.toRadians(5.0)) {
            return 0.0;
        }

        double pdOutput = (PARAMS.kP * headingErrorRad) - (PARAMS.kD * safeAngVel);
        // Apply static-friction feedforward only when outside tolerance AND PD is driving toward target
        // so kS never counteracts D-term braking when approaching the target angle fast.
        double frictionFf = (Math.abs(headingErrorRad) > toleranceRad && (pdOutput * headingErrorRad) > 0.0)
                ? Math.copySign(PARAMS.kS, headingErrorRad)
                : 0.0;

        double rawPower = pdOutput + frictionFf;
        return Range.clip(rawPower, -PARAMS.maxTurnPower, PARAMS.maxTurnPower);
    }

    /**
     * Computes and applies normalized 4-wheel Mecanum motor powers directly to {@code drive}.
     *
     * <p>Avoids two issues in RoadRunner quickstart's {@code MecanumDrive.setDrivePowers()}:
     * <ol>
     *     <li>{@code new MecanumKinematics(1)} halves angular velocity ({@code 0.5 * trackWidth * omega}).</li>
     *     <li>{@code Math.max(maxPowerMag, power.value())} omits {@code Math.abs()}, failing to scale wheel powers {@code < -1.0}.</li>
     * </ol>
     *
     * @param drive        Initialized {@link MecanumDrive} instance.
     * @param robotVx      Robot-frame forward power (+X forward).
     * @param robotVy      Robot-frame lateral power (+Y leftward, -Y rightward).
     * @param turnPowerCcw Counter-clockwise rotational power (+CCW, -CW).
     */
    public static void applyMecanumWheelPowers(
            MecanumDrive drive,
            double robotVx,
            double robotVy,
            double turnPowerCcw) {
        double frontLeftPower  = robotVx - robotVy - turnPowerCcw;
        double frontRightPower = robotVx + robotVy + turnPowerCcw;
        double backLeftPower   = robotVx + robotVy - turnPowerCcw;
        double backRightPower  = robotVx - robotVy + turnPowerCcw;

        double maxMag = Math.max(1.0, Math.max(
                Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
                Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))
        ));

        drive.leftFront.setPower(frontLeftPower / maxMag);
        drive.rightFront.setPower(frontRightPower / maxMag);
        drive.leftBack.setPower(backLeftPower / maxMag);
        drive.rightBack.setPower(backRightPower / maxMag);
    }

    /**
     * Wraps any angle in radians into the range {@code (-pi, pi]}.
     */
    public static double wrapAngleRadians(double angleRad) {
        double wrapped = Math.IEEEremainder(angleRad, 2.0 * Math.PI);
        if (wrapped <= -Math.PI) {
            wrapped += 2.0 * Math.PI;
        }
        return wrapped;
    }

    private static double applyDeadband(double value, double deadband) {
        if (Math.abs(value) < deadband) {
            return 0.0;
        }
        return Math.copySign((Math.abs(value) - deadband) / (1.0 - deadband), value);
    }
}
