package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;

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
            limelight = null;
        }

        double currentVoltage = readBatteryVoltage();
        double minVoltage = (currentVoltage >= 1.0) ? currentVoltage : Double.POSITIVE_INFINITY;
        long lastVoltageReadNano = System.nanoTime();

        // While waiting for START, show gamepad assignment (Start+A = gamepad1, Start+B = gamepad2),
        // battery voltage, Pinpoint status, and which hub/port each motor is configured on.
        while (opModeInInit()) {
            long now = System.nanoTime();
            if ((now - lastVoltageReadNano) >= 250_000_000L) {
                currentVoltage = readBatteryVoltage();
                if (currentVoltage >= 1.0 && currentVoltage < minVoltage) {
                    minVoltage = currentVoltage;
                }
                lastVoltageReadNano = now;
            }
            if (drive.localizer instanceof PinpointLocalizer) {
                drive.localizer.update();
                telemetry.addData("Pinpoint Status", ((PinpointLocalizer) drive.localizer).getDeviceStatus());
            }
            telemetry.addData("Battery Voltage", currentVoltage >= 1.0 ? String.format("%.2f V", currentVoltage) : "NO VOLTAGE SENSOR (<1V)");
            for (LynxModule module : allHubs) {
                telemetry.addData("Hub Addr " + module.getModuleAddress(),
                        "FW: %s", module.getNullableFirmwareVersionString());
            }
            if (limelight == null) {
                telemetry.addData("Limelight Status", "Not hardware-mapped (Optional Hook Ready)");
            }
            reportDriveMotorWiring(drive, shooterSubsystem.shooterMotor);
            telemetry.addData("gamepad1", gamepadStatus(gamepad1, "Start+A"));
            telemetry.addData("gamepad2", gamepadStatus(gamepad2, "Start+B"));
            telemetry.addData("Status", "BioBuzz TeleOp Initialized! Ready to start.");
            telemetry.update();
            sleep(50);
        }

        waitForStart();

        while (opModeIsActive()) {
            // ----------------------------------------------------
            // 1. Driver Controls Input Read (supports both gamepad2 and gamepad1)
            // ----------------------------------------------------
            double deadband = AutoAimShooter.JOYSTICK_DEADBAND;
            // Pick ONE whole gamepad per loop (gamepad2 has priority) instead of mixing axes from
            // both controllers, so stick drift on the idle controller can never leak into the command.
            Gamepad driveGamepad = sticksActive(gamepad2, deadband) || !sticksActive(gamepad1, deadband)
                    ? gamepad2 : gamepad1;
            double rawX = driveGamepad.left_stick_x;
            double rawY = -driveGamepad.left_stick_y; // Invert so pushing the stick forward is positive
            double rawManualRx = driveGamepad.right_stick_x;
            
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
            long nowNano = System.nanoTime();
            if ((nowNano - lastVoltageReadNano) >= 250_000_000L) {
                currentVoltage = readBatteryVoltage();
                if (currentVoltage >= 1.0 && currentVoltage < minVoltage) {
                    minVoltage = currentVoltage;
                }
                lastVoltageReadNano = nowNano;
            }
            telemetry.addData("=== DRIVER STATUS ===", autoAimLockEnabled ? "AUTO-AIM LOCK [ON]" : "MANUAL DRIVE [OFF]");
            telemetry.addData("Battery (cur / min)", "%.2f V / %.2f V",
                    currentVoltage, minVoltage == Double.POSITIVE_INFINITY ? 0.0 : minVoltage);
            telemetry.addData("gamepad1", gamepadStatus(gamepad1, "Start+A"));
            telemetry.addData("gamepad2", gamepadStatus(gamepad2, "Start+B"));
            telemetry.addData("Drive Source", driveGamepad == gamepad2 ? "gamepad2" : "gamepad1");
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

    /** True if any drive stick axis on this gamepad is outside the deadband. */
    private static boolean sticksActive(Gamepad gp, double deadband) {
        return Math.abs(gp.left_stick_x) > deadband
                || Math.abs(gp.left_stick_y) > deadband
                || Math.abs(gp.right_stick_x) > deadband;
    }

    /** Human-readable gamepad assignment status for Driver Station telemetry. */
    private static String gamepadStatus(Gamepad gp, String assignCombo) {
        return gp.getGamepadId() == Gamepad.ID_UNASSOCIATED
                ? "NOT CONNECTED -> press " + assignCombo + " on the controller"
                : "connected";
    }

    /** Reads the lowest valid (>= 1.0 V) battery voltage across configured hubs without throwing. */
    private double readBatteryVoltage() {
        double minV = Double.POSITIVE_INFINITY;
        try {
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                double v = sensor.getVoltage();
                if (v >= 1.0 && v < minV) {
                    minV = v;
                }
            }
        } catch (Exception ignored) {
        }
        return minV == Double.POSITIVE_INFINITY ? 0.0 : minV;
    }

    /** Prints the configured hub/port of every motor so wiring mismatches are immediately visible. */
    private void reportDriveMotorWiring(MecanumDrive drive, DcMotorEx shooterMotor) {
        DcMotorEx[] motors = {drive.frontLeft, drive.frontRight, drive.backLeft, drive.backRight, shooterMotor};
        String[] names = {"frontLeft", "frontRight", "backLeft", "backRight", "shooterMotor"};
        for (int i = 0; i < motors.length; i++) {
            if (motors[i] != null) {
                telemetry.addData("Wiring " + names[i], "%s | port %d | %s",
                        motors[i].getConnectionInfo(), motors[i].getPortNumber(), motors[i].getDirection());
            }
        }
    }
}
