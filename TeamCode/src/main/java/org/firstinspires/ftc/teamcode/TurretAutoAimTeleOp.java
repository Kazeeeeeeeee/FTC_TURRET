package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Standalone TeleOp OpMode strictly for testing Part 1.1 ({@link TurretAimingController}).
 *
 * <p>Does not include Part 1 (chassis rotation aiming), Part 2, or Part 3:
 * <ul>
 *     <li>The 4 drivetrain wheels are <b>always</b> controlled manually by the driver using
 *         normal Universal-Wheel (Mecanum) controls on {@code gamepad1}.</li>
 *     <li>Turret auto-aiming starts <b>OFF</b>.</li>
 *     <li>Press {@code gamepad1.a} once to toggle <b>Turret Auto-Aiming ON</b> (tracks Red Basket 1 at (60, 84)).</li>
 *     <li>Press {@code gamepad1.a} again to toggle <b>Turret Auto-Aiming OFF</b> (immediately stops turret motor power).</li>
 *     <li>While Turret Auto-Aiming is OFF, hold {@code gamepad1.b} to return the turret to its 0° home position.</li>
 * </ul>
 */
@TeleOp(name = "TurretAutoAimTeleOp", group = "TeleOp")
public class TurretAutoAimTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Initialize MecanumDrive + PinpointLocalizer at starting pose (6, 113, 0°)
        // and initialize the turret motor at its 0° home position (0 ticks).
        MecanumDrive drive = new MecanumDrive(hardwareMap, TurretAimingController.getStartingPose());
        DcMotorEx turretMotor = TurretAimingController.initTurretMotor(hardwareMap);

        boolean turretAutoAimEnabled = false;
        boolean previousGamepadA = false;

        telemetry.addData("Status", "Initialized at (6, 113, 0°). Keep robot & turret still, then press PLAY.");
        telemetry.addData("Turret Motor", TurretAimingController.PARAMS.turretMotorName);
        telemetry.addData("anglePerTick", "%.6f deg/tick", TurretAimingController.getEffectiveAnglePerTick());
        telemetry.addData("Controls", "Press [A] to toggle Turret Auto-Aim | Hold [B] (when off) to Home Turret");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // 1. Rising-edge toggle on gamepad1.a for Part 1.1 Turret Auto-Aiming
            boolean currentGamepadA = gamepad1.a;
            if (currentGamepadA && !previousGamepadA) {
                turretAutoAimEnabled = !turretAutoAimEnabled;
                if (!turretAutoAimEnabled) {
                    TurretAimingController.stopTurret(turretMotor);
                }
            }
            previousGamepadA = currentGamepadA;

            // 2. Always run normal Universal-Wheel (Mecanum) driving on the 4 drivetrain wheels
            double rx = gamepad1.left_stick_x;
            double y  = -gamepad1.left_stick_y;
            double x  = gamepad1.right_stick_x;

            double theta = Math.atan2(y, x);
            double power = Math.hypot(x, y);

            double sin = Math.sin(theta - Math.PI / 4);
            double cos = Math.cos(theta - Math.PI / 4);
            double max = Math.max(Math.abs(sin), Math.abs(cos));

            double frontLeftPower  = (max == 0) ? rx  : (power * cos / max + rx);
            double frontRightPower = (max == 0) ? -rx : (power * sin / max - rx);
            double backLeftPower   = (max == 0) ? rx  : (power * sin / max - rx);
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

            // 3. Run Part 1.1 Turret Position Controller (or update Pinpoint in background when off)
            if (turretAutoAimEnabled) {
                TurretAimingController.TurretAimingStatus status =
                        TurretAimingController.autoAimTurretDefaultBasket(drive, turretMotor);

                if (!status.isCalibrated) {
                    telemetry.addLine("WARNING: anglePerTick is uncalibrated! Run TurretAnglePerTickTest first.");
                }
                telemetry.addData("Turret Mode", "AUTO-AIMING [Press A to stop]");
                telemetry.addData("Target Basket", "(%.1f, %.1f)",
                        status.targetBasket.x, status.targetBasket.y);
                telemetry.addData("Robot Pose (in, deg)", "X: %.2f | Y: %.2f | Heading: %.2f°",
                        status.currentRobotPose.position.x,
                        status.currentRobotPose.position.y,
                        status.getRobotHeadingDeg());
                telemetry.addData("Distance to Basket (in)", "%.2f", status.distanceInches);
                telemetry.addData("Turret CW Angle (deg)", "Cmd: %.2f° | Cur: %.2f° | Err: %.2f°",
                        status.commandedTurretFromHomeCwDeg,
                        status.currentTurretFromHomeCwDeg,
                        status.turretErrorCwDeg);
                telemetry.addData("Turret Ticks", "Target: %d | Current: %d",
                        status.targetTicks, status.currentTicks);
                telemetry.addData("Within Soft Limits", status.isWithinSoftLimits ? "YES" : "CLAMPED");
                telemetry.addData("Aligned", status.isAligned ? "YES" : "NO");
            } else {
                // Keep Pinpoint localization updated continuously while driving with turret auto-aim off
                drive.updatePoseEstimate();
                Pose2d pose = drive.localizer.getPose();

                if (gamepad1.b) {
                    TurretAimingController.holdTurretHome(turretMotor);
                    telemetry.addData("Turret Mode", "RETURNING TO 0° HOME [Release B to stop]");
                } else {
                    TurretAimingController.stopTurret(turretMotor);
                    telemetry.addData("Turret Mode", "OFF [Press A to Auto-Aim | Hold B to Home]");
                }

                int currentTicks = turretMotor.getCurrentPosition();
                double effectiveAnglePerTick = TurretAimingController.getEffectiveAnglePerTick();
                double currentCwDeg = Math.abs(effectiveAnglePerTick) < 100.0
                        ? (currentTicks * effectiveAnglePerTick)
                        : 0.0;

                telemetry.addData("Robot Pose (in, deg)", "X: %.2f | Y: %.2f | Heading: %.2f°",
                        pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
                telemetry.addData("Turret Position", "%d ticks (%.2f° CW)", currentTicks, currentCwDeg);
            }

            telemetry.update();
        }
    }
}
