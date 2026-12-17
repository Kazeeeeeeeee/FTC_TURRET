package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Module 2 — Tuning Section 3 (Far-Range Air-Drag Curve Anchor Tuner at (12, 20, 0°)).
 *
 * <p>Purpose:
 * <ul>
 *     <li>Place the robot at {@code (12.0, 20.0, 0°)} (exact 80.00 inches from Red Basket 1 at {@code (60, 84)}).</li>
 *     <li>Captures real-world aerodynamic drag and spin lift at long distance so long-court shots do not fall short.</li>
 *     <li>Adjust the <b>single FTC Dashboard variable</b> {@link #TUNING_SHOOTER_OUTPUT} while the shooter
 *         spins continuously and press {@code gamepad1.a} to feed samples into the shooter wheels.</li>
 *     <li>Optional: Press {@code gamepad1.b} to toggle in-place auto-aim rotation toward Red Basket 1 (+53.13°).</li>
 *     <li>Once optimal, record {@link #TUNING_SHOOTER_OUTPUT} into {@code ShooterController.PARAMS.farShotOutput}.</li>
 * </ul>
 */
@Config
@TeleOp(name = "3. ShooterFarRangeTuner (12, 20)", group = "ShooterTuning")
public class ShooterFarRangeTuner extends LinearOpMode {

    /**
     * SINGLE FTC DASHBOARD TUNING VARIABLE for far-range (12, 20) -> Red Basket 1 (80.00 in).
     */
    public static double TUNING_SHOOTER_OUTPUT = 0.80;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        MecanumDrive drive = new MecanumDrive(hardwareMap, ShooterController.FAR_TUNING_POSE);
        ShooterController.ShooterHardware shooter = ShooterController.initShooter(hardwareMap);

        boolean autoAimInPlace = false;
        boolean previousGamepadB = false;

        telemetry.addLine("=== Module 2: Far-Range Shooter Tuner ===");
        telemetry.addData("Robot Placement", "(12.0, 20.0, 0.0°) -> 80.00 in to Red Basket 1 (60, 84)");
        telemetry.addData("Dashboard Variable", "ShooterFarRangeTuner -> TUNING_SHOOTER_OUTPUT");
        telemetry.addData("Controls", "Hold [A] = Push Sample | Tap [B] = Toggle In-Place Aim (+53.13°)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            PoseVelocity2d vel = drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();

            boolean currentGamepadB = gamepad1.b;
            if (currentGamepadB && !previousGamepadB) {
                autoAimInPlace = !autoAimInPlace;
                if (!autoAimInPlace) {
                    AimingController.applyMecanumWheelPowers(drive, 0.0, 0.0, 0.0);
                }
            }
            previousGamepadB = currentGamepadB;

            double targetHeadingRad = AimingController.calculateTargetHeadingRad(pose, ShooterController.RED_BASKET_1);
            double headingErrorRad = AimingController.wrapAngleRadians(targetHeadingRad - pose.heading.toDouble());

            if (autoAimInPlace) {
                double turnPower = AimingController.computeTurnPower(headingErrorRad, vel.angVel);
                AimingController.applyMecanumWheelPowers(drive, 0.0, 0.0, turnPower);
            } else {
                AimingController.applyMecanumWheelPowers(drive, 0.0, 0.0, 0.0);
            }

            double appliedCommand = ShooterController.applyDirectTuningOutput(
                    drive, shooter, TUNING_SHOOTER_OUTPUT);
            boolean isFeeding = ShooterController.updateSampleFeed(shooter, gamepad1.a);

            double measuredTicksPerSec = shooter.primaryMotor.getVelocity();
            double measuredRpm = (measuredTicksPerSec / Math.max(1.0, ShooterController.PARAMS.shooterTicksPerRev)) * 60.0;
            double distanceIn = Math.hypot(
                    ShooterController.RED_BASKET_1.x - pose.position.x,
                    ShooterController.RED_BASKET_1.y - pose.position.y
            );

            telemetry.addLine("=== Far-Range Shooter Tuner @ (12, 20) ===");
            telemetry.addData("Control Mode", ShooterController.PARAMS.useVelocityControl
                    ? "ANGULAR VELOCITY (ticks/sec)" : "12V COMPENSATED POWER [0..1]");
            telemetry.addData("1. TUNING_SHOOTER_OUTPUT", "%.4f", TUNING_SHOOTER_OUTPUT);
            telemetry.addData("2. Applied Motor Command", "%.4f (Battery: %.2f V)",
                    appliedCommand, drive.voltageSensor.getVoltage());
            telemetry.addData("3. Measured Flywheel Speed", "%.1f ticks/s (%.0f RPM)",
                    measuredTicksPerSec, measuredRpm);
            telemetry.addData("4. Sample Feeder [Hold A]", isFeeding
                    ? "PUSHING SAMPLES (intake hook active)" : "IDLE");
            telemetry.addData("5. In-Place Auto-Aim [Tap B]", autoAimInPlace
                    ? String.format("ACTIVE (Err: %.2f°)", Math.toDegrees(headingErrorRad))
                    : String.format("OFF (Target Heading: %.2f°, Cur: %.2f°)",
                            Math.toDegrees(targetHeadingRad), Math.toDegrees(pose.heading.toDouble())));
            telemetry.addData("6. Distance to Red Basket 1", "%.2f in", distanceIn);
            telemetry.addLine("Record optimal value into ShooterController.PARAMS.farShotOutput");
            telemetry.update();
        }

        ShooterController.stopShooter(shooter);
    }
}
