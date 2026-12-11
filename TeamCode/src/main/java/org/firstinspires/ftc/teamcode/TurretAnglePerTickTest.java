package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Part 1.1 Calibration OpMode: Turret Angle-Per-Tick Manual Turn Test.
 *
 * <p>How to use:
 * <ol>
 *     <li>Align the turret to its 0° home position (facing the front of the robot) and press <b>INIT</b>.</li>
 *     <li>Press <b>PLAY</b>. The turret motor is unpowered in {@code FLOAT} mode so you can rotate it freely by hand.
 *         (Press {@code gamepad1.a} at any time if you want to re-zero the tick counter before turning.)</li>
 *     <li>Rotate the turret <b>360 degrees CLOCKWISE</b> (viewed from above).</li>
 *     <li>Read the <b>Signed Clockwise Ticks</b> value on the Driver Station screen (keep its {@code +} or {@code -} sign!),
 *         write it down manually, and update {@link #anglePerTick} below as {@code 360.0 / <measuredSignedTicks>}.</li>
 * </ol>
 */
@Config
@TeleOp(name = "TurretAnglePerTickTest", group = "Test")
public class TurretAnglePerTickTest extends LinearOpMode {

    // TODO: Ensure your Robot Controller configuration has the turret motor named "turretMotor" (or update this name)
    public static String TURRET_MOTOR_NAME = "turretMotor";

    // Optional direction configuration for the turret motor
    public static DcMotorSimple.Direction TURRET_MOTOR_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // TODO: After rotating the turret 360° CLOCKWISE by hand, replace 1.0 below with your measured signed ticks
    //       (keep the negative sign if telemetry reported negative ticks for a clockwise turn!), e.g.:
    //       public static double anglePerTick = 360.0 / 2880.0;
    public static double anglePerTick = 360.0 / 1.0;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        DcMotorEx turretMotor = hardwareMap.get(DcMotorEx.class, TURRET_MOTOR_NAME);
        turretMotor.setDirection(TURRET_MOTOR_DIRECTION);

        // Reset encoder to 0 and leave motor unpowered (FLOAT) so the user can turn the turret freely by hand
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turretMotor.setPower(0.0);

        int zeroOffsetTicks = 0;
        boolean previousGamepadA = false;

        telemetry.addData("Status", "Turret encoder reset to 0 (FLOAT mode).");
        telemetry.addData("Turret Motor Config", TURRET_MOTOR_NAME);
        telemetry.addData("Instruction", "Press PLAY, then turn turret 360° CLOCKWISE by hand.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            int rawTicks = turretMotor.getCurrentPosition();

            // Optional rising-edge re-zero on gamepad1.a in case the user adjusts starting alignment after PLAY
            boolean currentGamepadA = gamepad1.a;
            if (currentGamepadA && !previousGamepadA) {
                zeroOffsetTicks = rawTicks;
            }
            previousGamepadA = currentGamepadA;

            int ticksTraveled = rawTicks - zeroOffsetTicks;
            double estimatedClockwiseAngleDeg = ticksTraveled * anglePerTick;

            telemetry.addLine("=== Turret 360° Clockwise Angle-Per-Tick Test ===");
            telemetry.addData("1. Instruction", "Turn turret 360° CLOCKWISE (Press [A] to re-zero)");
            telemetry.addData("2. Signed Clockwise Ticks", ticksTraveled);

            if (ticksTraveled != 0) {
                double calculatedDegPerTick = 360.0 / (double) ticksTraveled;
                telemetry.addData("3. Manual Formula (at 360° CW)",
                        "360.0 / %d.0  (= %.6f deg/tick)", ticksTraveled, calculatedDegPerTick);
            } else {
                telemetry.addData("3. Manual Formula (at 360° CW)", "Waiting for clockwise rotation...");
            }

            telemetry.addData("4. Current anglePerTick", "%.6f deg/tick", anglePerTick);
            telemetry.addData("5. Verified CW Angle (deg)", "%.2f°", estimatedClockwiseAngleDeg);
            telemetry.update();
        }
    }
}
