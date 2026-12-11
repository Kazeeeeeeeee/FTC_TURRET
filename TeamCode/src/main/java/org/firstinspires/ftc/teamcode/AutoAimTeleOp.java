package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * TeleOp OpMode for testing Module 1 ({@link AimingController}).
 *
 * <ul>
 *     <li>Starts in <b>Normal Universal-Wheel (Mecanum) Drive Mode</b> (auto-aim OFF).</li>
 *     <li>Press {@code gamepad1.a} once to toggle <b>Auto-Aiming Mode ON</b> (targets Red Basket 1 at (60, 84)).</li>
 *     <li>Press {@code gamepad1.a} again to toggle <b>Auto-Aiming Mode OFF</b> and return to normal driving.</li>
 * </ul>
 */
@TeleOp(name = "AutoAimTeleOp", group = "TeleOp")
public class AutoAimTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {
        // Mirror telemetry to both the FTC Driver Station and FTC Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Initialize MecanumDrive + PinpointLocalizer at the measured starting pose (6, 113, 0°).
        // Keep the robot stationary during INIT while Pinpoint calibrates its IMU.
        MecanumDrive drive = new MecanumDrive(hardwareMap, AimingController.getStartingPose());

        boolean autoAimEnabled = false;
        boolean previousGamepadA = false;

        telemetry.addData("Status", "Initialized at (6, 113, 0°). Keep robot still, then press PLAY.");
        telemetry.addData("Mode", "NORMAL DRIVE (Press [A] after start to toggle Auto-Aim)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Rising-edge toggle on gamepad1.a
            boolean currentGamepadA = gamepad1.a;
            if (currentGamepadA && !previousGamepadA) {
                autoAimEnabled = !autoAimEnabled;
            }
            previousGamepadA = currentGamepadA;

            if (autoAimEnabled) {
                // Module 1 call: updates Pinpoint pose, drives field-centrically (+X forward, -Y right),
                // and auto-rotates chassis toward Red Basket 1 (60, 84)
                AimingController.AimingStatus aimingStatus =
                        AimingController.autoAimDefaultBasket(drive, gamepad1);

                Pose2d pose = aimingStatus.currentPose;
                telemetry.addData("Mode", "AUTO-AIMING [Press A to stop]");
                telemetry.addData("Target Basket", "(%.1f, %.1f)",
                        aimingStatus.targetBasket.x, aimingStatus.targetBasket.y);
                telemetry.addData("Robot Pose (in, deg)", "X: %.2f | Y: %.2f | Heading: %.2f°",
                        pose.position.x, pose.position.y, aimingStatus.getCurrentHeadingDeg());
                telemetry.addData("Distance to Basket (in)", "%.2f", aimingStatus.distanceInches);
                telemetry.addData("Target Heading (deg)", "%.2f°", aimingStatus.getTargetHeadingDeg());
                telemetry.addData("Heading Error (deg)", "%.2f°", aimingStatus.getHeadingErrorDeg());
                telemetry.addData("Turn Power", "%.3f", aimingStatus.turnPower);
                telemetry.addData("Aligned", aimingStatus.isAligned ? "YES" : "NO");
            } else {
                // Keep Pinpoint localization updated continuously while driving in normal mode
                // so the robot knows its exact field coordinates the instant [A] is pressed
                drive.updatePoseEstimate();
                Pose2d pose = drive.localizer.getPose();

                // Normal Universal-Wheel (Mecanum) driving logic on gamepad1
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

                telemetry.addData("Mode", "NORMAL DRIVE [Press A to Auto-Aim]");
                telemetry.addData("Robot Pose (in, deg)", "X: %.2f | Y: %.2f | Heading: %.2f°",
                        pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
            }

            telemetry.update();
        }
    }
}
