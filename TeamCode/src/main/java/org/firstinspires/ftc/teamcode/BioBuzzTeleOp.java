package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

/**
 * BioBuzz FTC TeleOp Mode.
 *
 * Driver Controls (supports both gamepad2 and gamepad1 so Start+A or Start+B both work):
 * - left_stick_x / left_stick_y: Field/Robot relative translation (x, y)
 * - right_stick_x: Manual rotation (rx)
 * - x (toggle): Toggle Chassis Auto-Aim Heading Lock ON/OFF
 * - a (toggle): Toggle Sample Type (SMALL <-> LARGE)
 * - y (toggle): Toggle Shoot-on-the-Move (SOTM) Compensation ON/OFF
 * - right_trigger (> 0.2) or b: Spin up shooter motor
 * - left_bumper: Reset Pinpoint Pose to Match Start Pose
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
        
        // Initial spawn pose in Top-Right (0,0) field frame: (6.0, 113.8, 0.0 deg) -> RR (-66.0, 41.8, 0.0 deg)
        com.acmerobotics.roadrunner.Pose2d startPose = AutoAimShooter.fieldToRrPose(
                AutoAimShooter.INIT_ROBOT_X,
                AutoAimShooter.INIT_ROBOT_Y,
                AutoAimShooter.INIT_ROBOT_HEADING_DEG
        );
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);
        
        shooterSubsystem.init(hardwareMap, drive);

        // Optimize performance using Lynx Bulk Caching (MANUAL mode, cleared once per loop)
        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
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
            // 1. Driver Controls Input Read (supports both gamepad2 and gamepad1)
            // ----------------------------------------------------
            double deadband = AutoAimShooter.JOYSTICK_DEADBAND;
            double rawX = Math.abs(gamepad2.left_stick_x) > deadband ? gamepad2.left_stick_x : gamepad1.left_stick_x;
            double rawY = Math.abs(gamepad2.left_stick_y) > deadband ? -gamepad2.left_stick_y : -gamepad1.left_stick_y;
            double rawManualRx = Math.abs(gamepad2.right_stick_x) > deadband ? gamepad2.right_stick_x : gamepad1.right_stick_x;
            
            // Joystick Deadband
            double x = Math.abs(rawX) > deadband ? rawX : 0.0;
            double y = Math.abs(rawY) > deadband ? rawY : 0.0;
            double manualRx = Math.abs(rawManualRx) > deadband ? rawManualRx : 0.0;

            // Button X (Rising Edge Toggle): Chassis Auto-Aim Heading Lock
            boolean currentX = gamepad2.x || gamepad1.x;
            if (currentX && !lastGamepad2X) {
                autoAimLockEnabled = !autoAimLockEnabled;
            }
            lastGamepad2X = currentX;

            // Button A (Rising Edge Toggle): Sample Type Switch (SMALL <-> LARGE)
            boolean currentA = gamepad2.a || gamepad1.a;
            if (currentA && !lastGamepad2A) {
                activeSampleType = (activeSampleType == AutoAimShooter.SampleType.SMALL) ?
                        AutoAimShooter.SampleType.LARGE : AutoAimShooter.SampleType.SMALL;
            }
            lastGamepad2A = currentA;

            // Button Y (Rising Edge Toggle): SOTM Compensation ON/OFF
            boolean currentY = gamepad2.y || gamepad1.y;
            if (currentY && !lastGamepad2Y) {
                enableSOTM = !enableSOTM;
            }
            lastGamepad2Y = currentY;

            // Shooter Spin-Up: Right Trigger or Button B
            boolean spinUpShooter = (gamepad2.right_trigger > 0.2) || gamepad2.b
                    || (gamepad1.right_trigger > 0.2) || gamepad1.b;

            // Left Bumper: Reset Pinpoint Pose to Initial Match Pose (6.0, 113.8, 0.0 deg)
            boolean currentLeftBumper = gamepad2.left_bumper || gamepad1.left_bumper;
            if (currentLeftBumper && !lastGamepad2LeftBumper) {
                if (shooterSubsystem.drive != null) {
                    shooterSubsystem.drive.localizer.setPose(AutoAimShooter.fieldToRrPose(
                            AutoAimShooter.INIT_ROBOT_X,
                            AutoAimShooter.INIT_ROBOT_Y,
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
            // 3. Clear Bulk Cache (MANUAL mode: once per loop)
            // ----------------------------------------------------
            for (LynxModule module : allHubs) {
                module.clearBulkCache();
            }

            // ----------------------------------------------------
            // 4. Subsystem Frame Update (One Line Orchestration)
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
            // 5. Haptic Feedback (Gamepad Rumble) on Ready-to-Shoot
            // ----------------------------------------------------
            boolean readyToShoot = shooterSubsystem.isReadyToShoot();
            if (readyToShoot && !lastReadyState) {
                gamepad2.rumble(500);
                gamepad1.rumble(500);
            }
            lastReadyState = readyToShoot;

            // ----------------------------------------------------
            // 6. Driver Station Telemetry Output
            // ----------------------------------------------------
            telemetry.addData("=== DRIVER STATUS ===", autoAimLockEnabled ? "AUTO-AIM LOCK [ON]" : "MANUAL DRIVE [OFF]");
            telemetry.addData("GP1 Sticks (x/y/rx)", "%.2f / %.2f / %.2f",
                    gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);
            telemetry.addData("GP2 Sticks (x/y/rx)", "%.2f / %.2f / %.2f",
                    gamepad2.left_stick_x, -gamepad2.left_stick_y, gamepad2.right_stick_x);
            telemetry.addData("Drive Cmd (x/y/rx)", "%.2f / %.2f / %.2f", x, y, manualRx);
            if (drive.localizer instanceof PinpointLocalizer) {
                telemetry.addData("Pinpoint Status", ((PinpointLocalizer) drive.localizer).getDeviceStatus());
            }
            telemetry.addData("Active Sample", activeSampleType.name());
            telemetry.addData("SOTM Enabled", enableSOTM);
            telemetry.addData("Spinup Active", spinUpShooter);

            // Dashboard telemetry is sent from inside sendTelemetry
            shooterSubsystem.sendTelemetry(telemetry);

            telemetry.update();
        }

        shooterSubsystem.stop();

        if (limelight != null) {
            limelight.stop();
        }
    }
}
