package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Module 2 — Tuning Section 3 (Drivable Far-Range Air-Drag Curve Anchor Tuner).
 *
 * <p>Automatically follows {@code ShooterController.PARAMS.useMovingTurret}:
 * <ul>
 *     <li>{@code false} = Fixed-angle shooter aiming via Module 1 ({@link AimingController}).</li>
 *     <li>{@code true}  = Moving turret position aiming via Module 1.1 ({@link TurretAimingController});
 *         pops out a telemetry warning if {@code anglePerTick} is still 0 or uncalibrated.</li>
 * </ul>
 */
@Config
@TeleOp(name = "3. ShooterFarRangeTuner (Drive to 12, 20)", group = "ShooterTuning")
public class ShooterFarRangeTuner extends LinearOpMode {

    /**
     * SINGLE FTC DASHBOARD TUNING VARIABLE for far-range (~80.00 in to Red Basket 1).
     */
    public static double TUNING_SHOOTER_OUTPUT = 0.80;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        MecanumDrive drive = new MecanumDrive(hardwareMap, ShooterController.getStartingPose());
        ShooterController.ShooterHardware shooter = ShooterController.initShooter(hardwareMap);

        boolean autoAimEnabled = true;
        boolean previousGamepadB = false;

        Vector2d targetSpot = ShooterController.FAR_TUNING_TARGET_POS;

        telemetry.addLine("=== Module 2: Far-Range Shooter Tuner (Drivable) ===");
        String initWarning = ShooterController.getAimingConfigurationWarning(shooter);
        if (initWarning != null) {
            telemetry.addLine(initWarning);
        }
        telemetry.addData("Aiming Module", ShooterController.getSelectedAimingModuleName());
        telemetry.addData("Start Pose", "(6.0, 113.0, 0.0°) -> Drive to (%.1f, %.1f)", targetSpot.x, targetSpot.y);
        telemetry.addData("Dashboard Variable", "ShooterFarRangeTuner -> TUNING_SHOOTER_OUTPUT");
        telemetry.addData("Controls", "Drive to spot | Hold [A] = Push Sample | Tap [B] = Toggle Auto-Aim");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean currentGamepadB = gamepad1.b;
            if (currentGamepadB && !previousGamepadB) {
                autoAimEnabled = !autoAimEnabled;
            }
            previousGamepadB = currentGamepadB;

            ShooterController.TuningDriveAndAimStatus aimStatus =
                    ShooterController.driveForTuning(drive, shooter, gamepad1, autoAimEnabled);
            Pose2d pose = aimStatus.currentPose;

            double appliedCommand = ShooterController.applyDirectTuningOutput(
                    drive, shooter, TUNING_SHOOTER_OUTPUT);
            boolean isFeeding = ShooterController.updateSampleFeed(shooter, gamepad1.a);

            double measuredTicksPerSec = shooter.primaryMotor.getVelocity();
            double measuredRpm = (measuredTicksPerSec / Math.max(1.0, ShooterController.PARAMS.shooterTicksPerRev)) * 60.0;
            double offsetToSpotX = targetSpot.x - pose.position.x;
            double offsetToSpotY = targetSpot.y - pose.position.y;

            telemetry.addLine("=== Far-Range Shooter Tuner (Target Spot: 12.0, 20.0) ===");
            if (aimStatus.hasWarning()) {
                telemetry.addLine(aimStatus.warningMessage);
            }
            telemetry.addData("Aiming Module", ShooterController.getSelectedAimingModuleName());
            telemetry.addData("Drive / Aim Mode [Tap B]", aimStatus.driveModeLabel);
            telemetry.addData("Robot Pose", "X: %.2f | Y: %.2f | Heading: %.2f°",
                    pose.position.x, pose.position.y, aimStatus.getRobotHeadingDeg());
            telemetry.addData("Offset to (12, 20)", "dX: %+.2f in | dY: %+.2f in",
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
                    "farShotOutput = %.4f | farRefDistanceInches = %.2f",
                    TUNING_SHOOTER_OUTPUT, aimStatus.distanceInches);
            telemetry.update();
        }

        ShooterController.stopShooter(shooter);
    }
}
