package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Module 2 — Tuning Section 1 (Drivable Mid-Range Reference Tuner).
 *
 * <p>Automatically follows {@code ShooterController.PARAMS.useMovingTurret}:
 * <ul>
 *     <li>{@code false} = Fixed-angle shooter aiming via Module 1 ({@link AimingController}).</li>
 *     <li>{@code true}  = Moving turret position aiming via Module 1.1 ({@link TurretAimingController});
 *         pops out a telemetry warning if {@code anglePerTick} is still 0 or uncalibrated.</li>
 * </ul>
 */
@Config
@TeleOp(name = "1. ShooterMidRangeTuner (Drive to 17, 116.5)", group = "ShooterTuning")
public class ShooterMidRangeTuner extends LinearOpMode {

    /**
     * SINGLE FTC DASHBOARD TUNING VARIABLE for mid-range (~53.90 in to Red Basket 1).
     * <ul>
     *     <li>If {@code ShooterController.PARAMS.useVelocityControl == false}: 12V nominal power in [0.0, 1.0].</li>
     *     <li>If {@code ShooterController.PARAMS.useVelocityControl == true}: angular velocity in ticks/sec.</li>
     * </ul>
     */
    public static double TUNING_SHOOTER_OUTPUT = 0.65;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        MecanumDrive drive = new MecanumDrive(hardwareMap, ShooterController.getStartingPose());
        ShooterController.ShooterHardware shooter = ShooterController.initShooter(hardwareMap);

        boolean autoAimEnabled = true;
        boolean previousGamepadB = false;

        Vector2d targetSpot = ShooterController.MID_TUNING_TARGET_POS;

        telemetry.addLine("=== Module 2: Mid-Range Shooter Tuner (Drivable) ===");
        String initWarning = ShooterController.getAimingConfigurationWarning(shooter);
        if (initWarning != null) {
            telemetry.addLine(initWarning);
        }
        telemetry.addData("Aiming Module", ShooterController.getSelectedAimingModuleName());
        telemetry.addData("Start Pose", "(6.0, 113.0, 0.0°) -> Drive to (%.1f, %.1f)", targetSpot.x, targetSpot.y);
        telemetry.addData("Dashboard Variable", "ShooterMidRangeTuner -> TUNING_SHOOTER_OUTPUT");
        telemetry.addData("Controls", "Drive to spot | Hold [A] = Push Sample | Tap [B] = Toggle Auto-Aim");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean currentGamepadB = gamepad1.b;
            if (currentGamepadB && !previousGamepadB) {
                autoAimEnabled = !autoAimEnabled;
            }
            previousGamepadB = currentGamepadB;

            // Automatically drives & aims using Module 1 or Module 1.1 based on ShooterController.PARAMS.useMovingTurret
            ShooterController.TuningDriveAndAimStatus aimStatus =
                    ShooterController.driveForTuning(drive, shooter, gamepad1, autoAimEnabled);
            Pose2d pose = aimStatus.currentPose;

            // Continually spin shooter motor(s) at the single FTC Dashboard variable
            double appliedCommand = ShooterController.applyDirectTuningOutput(
                    drive, shooter, TUNING_SHOOTER_OUTPUT);

            // Push samples into shooter wheels when user presses gamepad1.a
            boolean isFeeding = ShooterController.updateSampleFeed(shooter, gamepad1.a);

            double measuredTicksPerSec = shooter.primaryMotor.getVelocity();
            double measuredRpm = (measuredTicksPerSec / Math.max(1.0, ShooterController.PARAMS.shooterTicksPerRev)) * 60.0;
            double offsetToSpotX = targetSpot.x - pose.position.x;
            double offsetToSpotY = targetSpot.y - pose.position.y;

            telemetry.addLine("=== Mid-Range Shooter Tuner (Target Spot: 17.0, 116.5) ===");
            if (aimStatus.hasWarning()) {
                telemetry.addLine(aimStatus.warningMessage);
            }
            telemetry.addData("Aiming Module", ShooterController.getSelectedAimingModuleName());
            telemetry.addData("Drive / Aim Mode [Tap B]", aimStatus.driveModeLabel);
            telemetry.addData("Robot Pose", "X: %.2f | Y: %.2f | Heading: %.2f°",
                    pose.position.x, pose.position.y, aimStatus.getRobotHeadingDeg());
            telemetry.addData("Offset to (17, 116.5)", "dX: %+.2f in | dY: %+.2f in",
                    offsetToSpotX, offsetToSpotY);
            telemetry.addData("Basket 1 Aiming", "Dist: %.2f in | %s | Aligned: %s",
                    aimStatus.distanceInches, aimStatus.aimingDetail, aimStatus.isAligned ? "YES" : "NO");
            telemetry.addData("1. TUNING_SHOOTER_OUTPUT", "%.4f (%s)", TUNING_SHOOTER_OUTPUT,
                    ShooterController.PARAMS.useVelocityControl ? "ticks/s" : "12V Power");
            telemetry.addData("2. Applied Command", "%.4f (Battery: %.2f V)",
                    appliedCommand, drive.voltageSensor.getVoltage());
            telemetry.addData("3. Flywheel Speed", "%.1f ticks/s (%.0f RPM)",
                    measuredTicksPerSec, measuredRpm);
            telemetry.addData("4. Sample Feeder [Hold A]", isFeeding
                    ? "PUSHING SAMPLES (intake hook active)" : "IDLE");
            telemetry.addData("Save to ShooterController",
                    "midRefShotOutput = %.4f | midRefDistanceInches = %.2f",
                    TUNING_SHOOTER_OUTPUT, aimStatus.distanceInches);
            telemetry.update();
        }

        ShooterController.stopShooter(shooter);
    }
}
