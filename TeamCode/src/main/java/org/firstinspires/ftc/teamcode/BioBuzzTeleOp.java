package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * BioBuzz FTC TeleOp Mode.
 *
 * Driver Controls (gamepad2):
 * - left_stick_x / left_stick_y: Field/Robot relative translation (x, y)
 * - right_stick_x: Manual rotation (rx)
 * - gamepad2.x (toggle): Toggle Chassis Auto-Aim Heading Lock ON/OFF
 * - gamepad2.a (toggle): Toggle Sample Type (SMALL <-> LARGE)
 * - gamepad2.y (toggle): Toggle Shoot-on-the-Move (SOTM) Compensation ON/OFF
 * - gamepad2.right_trigger (> 0.2) or gamepad2.b: Spin up shooter motor
 * - gamepad2.left_bumper: Reset Pinpoint Pose to Match Start Pose
 * - Rumble feedback triggers automatically when isReadyToShoot() is true!
 */
@TeleOp(name = "BioBuzz TeleOp", group = "BioBuzz")
public class BioBuzzTeleOp extends LinearOpMode {

    private AutoAimShooter shooterSubsystem;
    private Limelight3A limelight;

    // Toggle states
    private boolean autoAimLockEnabled = false;
    private boolean enableSOTM = true;
    private AutoAimShooter.SampleType activeSampleType = AutoAimShooter.SampleType.SMALL;

    // Edge detection tracking variables
    private boolean lastGamepad2X = false;
    private boolean lastGamepad2A = false;
    private boolean lastGamepad2Y = false;
    private boolean lastGamepad2LeftBumper = false;
    private boolean lastReadyState = false;

    @Override
    public void runOpMode() {
        shooterSubsystem = new AutoAimShooter();
        shooterSubsystem.init(hardwareMap);

        // Optimize performance using Lynx Bulk Caching (AUTO mode)
        for (com.qualcomm.hardware.lynx.LynxModule module : hardwareMap.getAll(com.qualcomm.hardware.lynx.LynxModule.class)) {
            module.setBulkCachingMode(com.qualcomm.hardware.lynx.LynxModule.BulkCachingMode.AUTO);
        }

        // Optional Limelight 3A Vision Hook
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(0);
            limelight.start();
        } catch (Exception e) {
            telemetry.addData("Limelight Status", "Not hardware-mapped (Optional Hook Ready)");
        }

        telemetry.addData("Status", "BioBuzz TeleOp Initialized! Ready to start.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // ----------------------------------------------------
            // 1. Driver Controls Input Read
            // ----------------------------------------------------
            double rawX = gamepad2.left_stick_x;
            double rawY = -gamepad2.left_stick_y; // Invert y so push forward is positive
            double rawManualRx = gamepad2.right_stick_x;
            
            // Joystick Deadband
            double x = Math.abs(rawX) > AutoAimShooter.JOYSTICK_DEADBAND ? rawX : 0.0;
            double y = Math.abs(rawY) > AutoAimShooter.JOYSTICK_DEADBAND ? rawY : 0.0;
            double manualRx = Math.abs(rawManualRx) > AutoAimShooter.JOYSTICK_DEADBAND ? rawManualRx : 0.0;

            // Button X (Rising Edge Toggle): Chassis Auto-Aim Heading Lock
            boolean currentGamepad2X = gamepad2.x;
            if (currentGamepad2X && !lastGamepad2X) {
                autoAimLockEnabled = !autoAimLockEnabled;
            }
            lastGamepad2X = currentGamepad2X;

            // Button A (Rising Edge Toggle): Sample Type Switch (SMALL <-> LARGE)
            boolean currentGamepad2A = gamepad2.a;
            if (currentGamepad2A && !lastGamepad2A) {
                activeSampleType = (activeSampleType == AutoAimShooter.SampleType.SMALL) ?
                        AutoAimShooter.SampleType.LARGE : AutoAimShooter.SampleType.SMALL;
            }
            lastGamepad2A = currentGamepad2A;

            // Button Y (Rising Edge Toggle): SOTM Compensation ON/OFF
            boolean currentGamepad2Y = gamepad2.y;
            if (currentGamepad2Y && !lastGamepad2Y) {
                enableSOTM = !enableSOTM;
            }
            lastGamepad2Y = currentGamepad2Y;

            // Shooter Spin-Up: Right Trigger or Button B
            boolean currentGamepad2B = gamepad2.b;
            boolean spinUpShooter = (gamepad2.right_trigger > 0.2) || currentGamepad2B;

            // Left Bumper: Reset Pinpoint Pose to Initial Match Pose (138.0, 30.2, 180.0 deg)
            boolean currentLeftBumper = gamepad2.left_bumper;
            if (currentLeftBumper && !lastGamepad2LeftBumper) {
                if (shooterSubsystem.pinpoint != null) {
                    shooterSubsystem.pinpoint.setPosition(new Pose2D(
                            DistanceUnit.INCH,
                            AutoAimShooter.INIT_ROBOT_X,
                            AutoAimShooter.INIT_ROBOT_Y,
                            AngleUnit.DEGREES,
                            AutoAimShooter.INIT_ROBOT_HEADING_DEG
                    ));
                }
            }
            lastGamepad2LeftBumper = currentLeftBumper;

            // ----------------------------------------------------
            // 2. Vision Hook Update
            // ----------------------------------------------------
            if (limelight != null) {
                shooterSubsystem.updateValidBasketsFromLimelight(limelight);
            }

            // ----------------------------------------------------
            // 3. Clear Bulk Cache (MANUAL mode if used) or let AUTO handle it
            // ----------------------------------------------------
            for (com.qualcomm.hardware.lynx.LynxModule module : hardwareMap.getAll(com.qualcomm.hardware.lynx.LynxModule.class)) {
                module.clearBulkCache();
            }

            // ----------------------------------------------------
            // 3. Subsystem Frame Update (One Line Orchestration)
            // ----------------------------------------------------
            shooterSubsystem.update(
                    x,
                    y,
                    manualRx,
                    autoAimLockEnabled,
                    activeSampleType,
                    spinUpShooter,
                    enableSOTM
            );

            // ----------------------------------------------------
            // 4. Haptic Feedback (Gamepad Rumble) on Ready-to-Shoot
            // ----------------------------------------------------
            boolean readyToShoot = shooterSubsystem.isReadyToShoot();
            if (readyToShoot && !lastReadyState) {
                gamepad2.rumble(500); // Pulse rumble for 500ms when locked and ready
            }
            lastReadyState = readyToShoot;

            // ----------------------------------------------------
            // 5. Driver Station Telemetry Output
            // ----------------------------------------------------
            telemetry.addData("=== DRIVER STATUS ===", autoAimLockEnabled ? "AUTO-AIM LOCK [ON]" : "MANUAL DRIVE [OFF]");
            telemetry.addData("Active Sample", activeSampleType.name());
            telemetry.addData("SOTM Enabled", enableSOTM);
            telemetry.addData("Spinup Active", spinUpShooter);

            // Dashboard telemetry is sent from inside sendTelemetry
            shooterSubsystem.sendTelemetry(telemetry);

            telemetry.update();
        }

        if (limelight != null) {
            limelight.stop();
        }
    }
}
