package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

/**
 * Module 2 — Tuning Section 0 (Optional Encoder &amp; Max Angular Velocity Diagnostic Tuner).
 *
 * <p>Purpose (only needed if your shooter motor has an encoder cable and you want closed-loop
 * {@code useVelocityControl = true} in {@link ShooterController}):
 * <ul>
 *     <li>Checks whether a shooter encoder is connected and verifies its direction sign (+).</li>
 *     <li>Spins the shooter motor at {@link #TUNING_TEST_POWER} (set to {@code 1.0} in FTC Dashboard)
 *         and measures peak {@code ticks/sec} so {@code ShooterController.PARAMS.maxShooterTicksPerSec}
 *         can compute exact velocity PIDF feedforward {@code F = 32767 / maxShooterTicksPerSec}.</li>
 *     <li>Also verifies the selected aiming module ({@code ShooterController.PARAMS.useMovingTurret})
 *         and warns if Module 1.1 is selected without a calibrated {@code anglePerTick}.</li>
 * </ul>
 */
@Config
@TeleOp(name = "0. ShooterMaxVelocityTuner", group = "ShooterTuning")
public class ShooterMaxVelocityTuner extends LinearOpMode {

    /**
     * SINGLE FTC DASHBOARD TUNING VARIABLE: Raw open-loop test power [0.0, 1.0].
     * Set to 1.0 in FTC Dashboard for ~3 seconds to record peak flywheel angular velocity.
     */
    public static double TUNING_TEST_POWER = 0.0;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        ShooterController.ShooterHardware shooter = ShooterController.initShooter(hardwareMap);
        DcMotorEx shooterMotor = shooter.primaryMotor;
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setPower(0.0);
        if (shooter.secondaryMotor != null) {
            shooter.secondaryMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shooter.secondaryMotor.setPower(0.0);
        }

        VoltageSensor voltageSensor = hardwareMap.voltageSensor.iterator().next();
        double peakTicksPerSec = 0.0;

        telemetry.addLine("=== Module 2: Shooter Encoder & Max Velocity Tuner ===");
        String initWarning = ShooterController.getAimingConfigurationWarning(shooter);
        if (initWarning != null) {
            telemetry.addLine(initWarning);
        }
        telemetry.addData("Aiming Module", ShooterController.getSelectedAimingModuleName());
        telemetry.addData("Shooter Motor", ShooterController.PARAMS.shooterMotorName);
        telemetry.addData("Instruction", "Press PLAY, then set TUNING_TEST_POWER = 1.0 in FTC Dashboard.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            double power = Range.clip(TUNING_TEST_POWER, 0.0, 1.0);
            shooterMotor.setPower(power);
            if (shooter.secondaryMotor != null) {
                shooter.secondaryMotor.setPower(power);
            }

            double liveTicksPerSec = shooterMotor.getVelocity();
            double voltage = voltageSensor.getVoltage();

            if (Math.abs(liveTicksPerSec) > Math.abs(peakTicksPerSec)) {
                peakTicksPerSec = liveTicksPerSec;
            }
            if (gamepad1.x) {
                peakTicksPerSec = 0.0;
            }

            double normalized12vMaxTicksPerSec = (voltage > 1.0)
                    ? (peakTicksPerSec * (12.0 / voltage))
                    : peakTicksPerSec;

            telemetry.addLine("=== Shooter Max Angular Velocity Diagnostic ===");
            String runtimeWarning = ShooterController.getAimingConfigurationWarning(shooter);
            if (runtimeWarning != null) {
                telemetry.addLine(runtimeWarning);
            }
            telemetry.addData("Aiming Module", ShooterController.getSelectedAimingModuleName());
            telemetry.addData("1. TUNING_TEST_POWER", "%.2f", power);
            telemetry.addData("2. Battery Voltage", "%.2f V", voltage);
            telemetry.addData("3. Live Velocity (ticks/s)", "%.1f", liveTicksPerSec);
            telemetry.addData("4. Peak Velocity (ticks/s)", "%.1f  [Press X to reset peak]", peakTicksPerSec);
            telemetry.addData("5. 12V-Normalized Max (ticks/s)", "%.1f", normalized12vMaxTicksPerSec);

            if (power >= 0.3 && Math.abs(liveTicksPerSec) < 5.0) {
                telemetry.addLine("STATUS: No encoder pulses detected -> keep useVelocityControl = false (12V Power Mode).");
            } else if (liveTicksPerSec < -5.0) {
                telemetry.addLine("WARNING: Velocity is NEGATIVE! Reverse shooterMotorDirection in ShooterController.");
            } else if (peakTicksPerSec > 50.0) {
                telemetry.addData("ACTION",
                        "Copy %.1f into ShooterController.PARAMS.maxShooterTicksPerSec", peakTicksPerSec);
            }
            telemetry.update();
        }

        ShooterController.stopShooter(shooter);
    }
}
