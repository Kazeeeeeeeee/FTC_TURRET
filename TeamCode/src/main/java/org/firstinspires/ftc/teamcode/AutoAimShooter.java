package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * BioBuzz Fixed Forward-Facing Variable-Speed Shooter Subsystem
 * with Chassis Auto-Aiming (Heading Lock) & Shoot-on-the-Move (SOTM) Compensation.
 *
 * All parameters are tunable via FTC Dashboard.
 */
@Config
public class AutoAimShooter {

    public enum SampleType {
        SMALL,
        LARGE
    }

    public enum BasketTarget {
        RED_RIGHT(84.0, 60.0, 56.0, 0.0, true),
        RED_LEFT(84.0, 84.0, 56.0, 180.0, false),
        BLUE_RIGHT(60.0, 60.0, 56.0, 0.0, false),
        BLUE_LEFT(60.0, 84.0, 56.0, 180.0, false);

        public double x;
        public double y;
        public double z;
        public double openingDirectionDeg;
        public boolean isShootable;

        BasketTarget(double x, double y, double z, double openingDirectionDeg, boolean isShootable) {
            this.x = x;
            this.y = y;
            this.z = z;
            this.openingDirectionDeg = openingDirectionDeg;
            this.isShootable = isShootable;
        }

        public void setShootable(boolean shootable) {
            this.isShootable = shootable;
        }
    }

    // ==========================================
    // FTC DASHBOARD TUNABLE PARAMETERS (@Config)
    // ==========================================

    // 1. Initial Robot Pose (Inches & Degrees)
    public static double INIT_ROBOT_X = 138.0;
    public static double INIT_ROBOT_Y = 30.2;
    public static double INIT_ROBOT_HEADING_DEG = 180.0;

    // 2. Odometry Parameters (goBILDA Pinpoint)
    public static double ODOMETRY_INCHES_PER_TICK = 40.0 / 23919.0; // Measured: 40 inches = 23919 ticks
    public static double X_POD_OFFSET_IN = 1.5;   // Pod X: 1.5 in Left of center
    public static double Y_POD_OFFSET_IN = -3.5;  // Pod Y: 3.5 in Behind center

    // 3. Fixed Shooter Mechanical Parameters (Extracted from bot.3mf CAD)
    public static double SHOOTER_OFFSET_FORWARD_IN = -1.42; // Shooter center is 1.417 in behind robot center
    public static double SHOOTER_OFFSET_LEFT_IN = 0.00;    // Laterally centered
    public static double ROLLER_RADIUS_IN = 1.89;          // GoBilda 96mm Rhino Wheel (48mm radius)
    public static double SHOOTER_GEAR_RATIO = 1.0;         // Direct drive 1:1
    public static double SHOOTER_RELEASE_HEIGHT_IN = 13.80;// Top wheel release height
    public static double LAUNCH_ANGLE_DEG = 60.0;          // Launch hood angle
    public static double SHOOTER_MOTOR_TICKS_PER_REV = 28.0; // HD Hex / Yellowjacket 1:1 encoder ticks
    public static double G_IN_PER_SEC2 = 386.09;           // Acceleration of gravity (in/s^2)

    // 4. Ballistics & Dual-Sample Tuning
    public static boolean USE_PHYSICS_MODEL = true;
    public static double SMALL_SAMPLE_SLIP_FACTOR = 0.85;  // Small sample slip coefficient
    public static double LARGE_SAMPLE_SLIP_FACTOR = 0.78;  // Large sample slip coefficient
    public static boolean USE_SHOOTER_VELOCITY_PID = true;
    public static double MAX_SHOOTER_TPS = 2500.0;         // Open-loop scaling maximum TPS

    // 5. Chassis Heading Lock PID Controller Tuning
    public static double HEADING_kP = 1.8;
    public static double HEADING_kD = 0.12;
    public static double HEADING_kS = 0.08;
    public static double HEADING_DEADBAND_DEG = 1.0;
    public static boolean INVERT_HEADING_RX = false;
    public static double MAX_AUTO_AIM_RX = 0.75;
    
    // 6. Latency Lookahead & SOTM Compensation Parameters
    public static boolean ENABLE_SHOOT_ON_THE_MOVE = true;
    public static double LATENCY_COMPENSATION_SEC = 0.08;  // 80ms lookahead
    public static double TOF_DRAG_SCALAR = 1.05;            // Aerodynamic drag correction factor
    public static double VELOCITY_FILTER_ALPHA = 0.35;      // EMA filter coefficient

    // 7. Readiness & Safety Tolerances
    public static double HEADING_TOLERANCE_DEG = 2.5;
    public static double VELOCITY_TOLERANCE_TPS = 50.0;
    public static double MIN_SHOOT_DISTANCE_IN = 20.0;
    public static double MAX_SHOOT_DISTANCE_IN = 120.0;
    public static boolean ENABLE_BASKET_ENTRY_CHECK = true;
    public static double BASKET_ENTRY_SECTOR_DEG = 75.0;
    public static double MAX_SOTM_LINEAR_VELOCITY_IN_PER_SEC = 60.0;
    public static double MAX_SOTM_ANGULAR_VELOCITY_RAD_PER_SEC = 3.0;

    // 8. Joystick Options
    public static double JOYSTICK_DEADBAND = 0.05;
    public static boolean FIELD_CENTRIC_WHEN_LOCKED = true;
    public static double DRIVER_VIEW_HEADING_OFFSET_DEG = 90.0;
    
    // 9. Shooter Velocity PIDF
    public static double SHOOTER_kP = 10.0;
    public static double SHOOTER_kI = 3.0;
    public static double SHOOTER_kD = 0.0;
    public static double SHOOTER_kF = 0.0;

    // ==========================================
    // HARDWARE DEVICES
    // ==========================================
    public DcMotorEx frontLeft;
    public DcMotorEx frontRight;
    public DcMotorEx backLeft;
    public DcMotorEx backRight;
    public DcMotorEx shooterMotor;
    public GoBildaPinpointDriver pinpoint;

    // ==========================================
    // SYSTEM RUNTIME STATE
    // ==========================================
    private BasketTarget activeBasket = BasketTarget.RED_RIGHT;

    // Robot Pose & Velocity
    private double robotX = INIT_ROBOT_X;
    private double robotY = INIT_ROBOT_Y;
    private double robotHeadingRad = Math.toRadians(INIT_ROBOT_HEADING_DEG);

    private double rawVx = 0.0;
    private double rawVy = 0.0;
    private double rawOmega = 0.0;

    private double fieldVx = 0.0;
    private double fieldVy = 0.0;
    private double fieldOmega = 0.0;

    // Shooter Position & Velocity
    private double shooterX = 0.0;
    private double shooterY = 0.0;
    private double shooterVx = 0.0;
    private double shooterVy = 0.0;

    // Predicted State (Latency Lookahead)
    private double predHeadingRad = 0.0;
    private double predShooterX = 0.0;
    private double predShooterY = 0.0;

    // Virtual Target Basket (SOTM)
    private double virtualBasketX = 84.0;
    private double virtualBasketY = 60.0;
    private double effectiveDistance = 61.68;
    private double timeOfFlight = 0.3;

    // Aiming & Heading Control
    private double globalAimRad = 0.0;
    private double headingErrorRad = 0.0;
    private double headingErrorDeg = 0.0;
    private double prevHeadingErrorRad = 0.0;
    private long lastLoopTimeNano = 0;
    private double autoAimRx = 0.0;

    // Mecanum Power Outputs
    private double frontLeftPower = 0.0;
    private double frontRightPower = 0.0;
    private double backLeftPower = 0.0;
    private double backRightPower = 0.0;

    // Shooter Controls & Readiness
    private double targetLaunchVelocityInPerSec = 0.0;
    private double targetMotorTps = 0.0;
    private double currentMotorTps = 0.0;
    private boolean autoAimLockActive = false;
    private boolean readyToShoot = false;
    private SampleType currentSampleType = SampleType.SMALL;

    /**
     * Helper to convert raw encoder ticks to inches using measured odometry resolution.
     */
    public static double rawTicksToInches(int ticks) {
        return ticks * ODOMETRY_INCHES_PER_TICK;
    }

    /**
     * Normalizes an angle in radians to the range [-PI, PI].
     */
    public static double normalizeRadians(double radians) {
        while (radians > Math.PI) radians -= 2.0 * Math.PI;
        while (radians < -Math.PI) radians += 2.0 * Math.PI;
        return radians;
    }

    /**
     * Subsystem Initialization. Configures drive motors, shooter motor, and goBILDA Pinpoint driver.
     */
    public void init(HardwareMap hardwareMap) {
        // 1. Initialize Mecanum Motors
        frontLeft = hardwareMap.get(DcMotorEx.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backLeft = hardwareMap.get(DcMotorEx.class, "backLeft");
        backRight = hardwareMap.get(DcMotorEx.class, "backRight");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // 2. Initialize Shooter Motor
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // 3. Initialize GoBilda Pinpoint Odometry Driver
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(X_POD_OFFSET_IN, Y_POD_OFFSET_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(1.0 / ODOMETRY_INCHES_PER_TICK, DistanceUnit.INCH);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD
        );
        pinpoint.resetPosAndIMU();
        
        long startTime = System.currentTimeMillis();
        while (System.currentTimeMillis() - startTime < 1500) {
            pinpoint.update();
            if (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
                break;
            }
        }
        
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, INIT_ROBOT_X, INIT_ROBOT_Y, AngleUnit.DEGREES, INIT_ROBOT_HEADING_DEG));

        lastLoopTimeNano = System.nanoTime();
    }

    /**
     * Main update loop executed every frame in TeleOp / Autonomous.
     *
     * @param x              Driver strafe translation input (gamepad2.left_stick_x)
     * @param y              Driver forward translation input (-gamepad2.left_stick_y)
     * @param manualRx       Driver manual rotation input (gamepad2.right_stick_x)
     * @param autoAimLock    Whether Chassis Heading Lock is active (gamepad2.x toggle)
     * @param sampleType     Active sample type (SMALL or LARGE)
     * @param spinUpShooter  Whether shooter motor should spin up
     * @param enableSOTM     Whether Shoot-on-the-Move compensation is enabled
     */
    public void update(double x, double y, double manualRx, boolean autoAimLock, SampleType sampleType, boolean spinUpShooter, boolean enableSOTM) {
        long currentNano = System.nanoTime();
        double dt = (currentNano - lastLoopTimeNano) * 1e-9;
        if (dt <= 0.0 || dt > 0.5) dt = 0.02; // Guard against time jumps
        lastLoopTimeNano = currentNano;

        this.autoAimLockActive = autoAimLock;
        this.currentSampleType = sampleType;

        // ----------------------------------------------------
        // 1. Read Odometry & Low-Pass Filter Velocities
        // ----------------------------------------------------
        pinpoint.update();
        Pose2D pos = pinpoint.getPosition();

        robotX = pos.getX(DistanceUnit.INCH);
        robotY = pos.getY(DistanceUnit.INCH);
        robotHeadingRad = pos.getHeading(AngleUnit.RADIANS);

        rawVx = pinpoint.getVelX(DistanceUnit.INCH);
        rawVy = pinpoint.getVelY(DistanceUnit.INCH);
        rawOmega = pinpoint.getHeadingVelocity(org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit.RADIANS);

        // Exponential Moving Average (EMA) Filter
        fieldVx = VELOCITY_FILTER_ALPHA * rawVx + (1.0 - VELOCITY_FILTER_ALPHA) * fieldVx;
        fieldVy = VELOCITY_FILTER_ALPHA * rawVy + (1.0 - VELOCITY_FILTER_ALPHA) * fieldVy;
        fieldOmega = VELOCITY_FILTER_ALPHA * rawOmega + (1.0 - VELOCITY_FILTER_ALPHA) * fieldOmega;

        // ----------------------------------------------------
        // 2. Rigid-Body Kinematics (Shooter Pivot Global Pose & Velocity)
        // ----------------------------------------------------
        double dx = SHOOTER_OFFSET_FORWARD_IN;
        double dy = SHOOTER_OFFSET_LEFT_IN;
        double cosH = Math.cos(robotHeadingRad);
        double sinH = Math.sin(robotHeadingRad);

        // Global shooter position
        shooterX = robotX + dx * cosH - dy * sinH;
        shooterY = robotY + dx * sinH + dy * cosH;

        // Tangential velocity (w x r)
        double vtX = -fieldOmega * (dx * sinH + dy * cosH);
        double vtY = fieldOmega * (dx * cosH - dy * sinH);

        shooterVx = fieldVx + vtX;
        shooterVy = fieldVy + vtY;

        // ----------------------------------------------------
        // 3. Latency Lookahead & 3-Step Iterative SOTM Solver
        // ----------------------------------------------------
        predHeadingRad = normalizeRadians(robotHeadingRad + fieldOmega * LATENCY_COMPENSATION_SEC);
        predShooterX = shooterX + shooterVx * LATENCY_COMPENSATION_SEC;
        predShooterY = shooterY + shooterVy * LATENCY_COMPENSATION_SEC;

        // Active basket selection
        BasketTarget targetBasket = activeBasket;

        effectiveDistance = Math.hypot(targetBasket.x - predShooterX, targetBasket.y - predShooterY);

        // 3-Step fixed-point iteration for SOTM time-of-flight convergence
        for (int step = 0; step < 3; step++) {
            double v0 = calculateTargetV0(effectiveDistance, targetBasket.z);
            double launchAngleRad = Math.toRadians(LAUNCH_ANGLE_DEG);
            double v0h = v0 * Math.cos(launchAngleRad);

            if (v0h > 1.0) {
                timeOfFlight = (effectiveDistance / v0h) * TOF_DRAG_SCALAR;
            } else {
                timeOfFlight = 0.3;
            }

            if (enableSOTM && ENABLE_SHOOT_ON_THE_MOVE) {
                virtualBasketX = targetBasket.x - shooterVx * timeOfFlight;
                virtualBasketY = targetBasket.y - shooterVy * timeOfFlight;
            } else {
                virtualBasketX = targetBasket.x;
                virtualBasketY = targetBasket.y;
            }

            effectiveDistance = Math.hypot(virtualBasketX - predShooterX, virtualBasketY - predShooterY);
        }

        // ----------------------------------------------------
        // 4. Global Aim Angle & Heading PID Calculation
        // ----------------------------------------------------
        globalAimRad = Math.atan2(virtualBasketY - predShooterY, virtualBasketX - predShooterX);
        headingErrorRad = normalizeRadians(globalAimRad - predHeadingRad);
        headingErrorDeg = Math.toDegrees(headingErrorRad);

        if (Math.abs(headingErrorDeg) < HEADING_DEADBAND_DEG) {
            autoAimRx = 0.0;
        } else {
            double feedforward = Math.copySign(HEADING_kS, headingErrorRad);
            // Replace numerical derivative with IMU's filtered angular velocity
            double rawPid = HEADING_kP * headingErrorRad + HEADING_kD * (-fieldOmega) + feedforward;
            
            // Note: positive rx turns robot CW (decreasing heading).
            // Positive headingErrorRad requires CCW turn (negative rx).
            autoAimRx = -rawPid;
            if (INVERT_HEADING_RX) {
                autoAimRx = -autoAimRx;
            }
            
            // Clamp auto-aim rx output
            autoAimRx = Math.max(-MAX_AUTO_AIM_RX, Math.min(MAX_AUTO_AIM_RX, autoAimRx));
        }

        // ----------------------------------------------------
        // 5. Mecanum Drive Mixing Formula
        // ----------------------------------------------------
        double finalRx = autoAimLock ? autoAimRx : manualRx;
        
        double mixX = x;
        double mixY = y;
        
        if (autoAimLock && FIELD_CENTRIC_WHEN_LOCKED) {
            // Optional Field-Centric Translation
            double viewHeadingRad = Math.toRadians(DRIVER_VIEW_HEADING_OFFSET_DEG);
            double rotX = x * Math.cos(robotHeadingRad - viewHeadingRad) + y * Math.sin(robotHeadingRad - viewHeadingRad);
            double rotY = -x * Math.sin(robotHeadingRad - viewHeadingRad) + y * Math.cos(robotHeadingRad - viewHeadingRad);
            mixX = rotX;
            mixY = rotY;
        }

        double theta = Math.atan2(mixY, mixX);
        double power = Math.hypot(mixX, mixY);

        double sin = Math.sin(theta - Math.PI / 4.0);
        double cos = Math.cos(theta - Math.PI / 4.0);
        double max = Math.max(Math.abs(sin), Math.abs(cos));

        if (max < 1e-6) max = 1.0;

        frontLeftPower = power * cos / max + finalRx;
        frontRightPower = power * sin / max - finalRx;
        backLeftPower = power * sin / max + finalRx;
        backRightPower = power * cos / max - finalRx;

        double scale = power + Math.abs(finalRx);
        if (scale > 1.0) {
            frontLeftPower /= scale;
            frontRightPower /= scale;
            backLeftPower /= scale;
            backRightPower /= scale;
        }

        frontLeft.setPower(frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(backLeftPower);
        backRight.setPower(backRightPower);

        // ----------------------------------------------------
        // 6. Shooter Ballistics & Motor Control
        // ----------------------------------------------------
        targetLaunchVelocityInPerSec = calculateTargetV0(effectiveDistance, targetBasket.z);

        if (USE_PHYSICS_MODEL) {
            double slipFactor = (sampleType == SampleType.SMALL) ? SMALL_SAMPLE_SLIP_FACTOR : LARGE_SAMPLE_SLIP_FACTOR;
            double wheelCircumference = 2.0 * Math.PI * ROLLER_RADIUS_IN;
            double wheelRps = (targetLaunchVelocityInPerSec / wheelCircumference) / slipFactor;
            double targetMotorRps = wheelRps * SHOOTER_GEAR_RATIO;
            targetMotorTps = targetMotorRps * SHOOTER_MOTOR_TICKS_PER_REV;
        } else {
            targetMotorTps = getLutTps(sampleType, effectiveDistance);
        }

        currentMotorTps = shooterMotor.getVelocity();

        if (spinUpShooter) {
            if (USE_SHOOTER_VELOCITY_PID) {
                if (shooterMotor.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
                    shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                }
                shooterMotor.setVelocityPIDFCoefficients(SHOOTER_kP, SHOOTER_kI, SHOOTER_kD, SHOOTER_kF);
                shooterMotor.setVelocity(targetMotorTps);
            } else {
                if (shooterMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                    shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
                double scaledPower = targetMotorTps / MAX_SHOOTER_TPS;
                shooterMotor.setPower(Math.max(-1.0, Math.min(1.0, scaledPower)));
            }
        } else {
            shooterMotor.setPower(0.0);
        }

        // ----------------------------------------------------
        // 7. Readiness & Basket Entry Angle Evaluation
        // ----------------------------------------------------
        evaluateReadiness(spinUpShooter);
    }

    /**
     * Computes the target launch velocity v0 (in/s) using physics equation.
     */
    private double calculateTargetV0(double distIn, double basketZIn) {
        double deltaH = basketZIn - SHOOTER_RELEASE_HEIGHT_IN;
        double thetaRad = Math.toRadians(LAUNCH_ANGLE_DEG);
        double cosTheta = Math.cos(thetaRad);
        double tanTheta = Math.tan(thetaRad);

        double denom = 2.0 * cosTheta * cosTheta * (distIn * tanTheta - deltaH);
        if (denom <= 1e-4) {
            return 0.0;
        }
        double v0Sq = (G_IN_PER_SEC2 * distIn * distIn) / denom;
        if (v0Sq <= 0.0) return 0.0;
        return Math.sqrt(v0Sq);
    }

    /**
     * Mode B: Empirical Lookup Table (LUT) for shooter motor TPS.
     */
    private double getLutTps(SampleType sampleType, double distIn) {
        if (sampleType == SampleType.SMALL) {
            // Empirical Small Sample Curve (Distance in inches -> Motor TPS)
            if (distIn <= 30.0) return 1200.0;
            if (distIn >= 110.0) return 2400.0;
            return 1200.0 + (distIn - 30.0) * ((2400.0 - 1200.0) / (110.0 - 30.0));
        } else {
            // Empirical Large Sample Curve
            if (distIn <= 30.0) return 1400.0;
            if (distIn >= 110.0) return 2600.0;
            return 1400.0 + (distIn - 30.0) * ((2600.0 - 1400.0) / (110.0 - 30.0));
        }
    }

    /**
     * Evaluates all 5 readiness conditions to determine if sample can be launched safely.
     */
    private void evaluateReadiness(boolean spinUpShooter) {
        boolean headingReady = Math.abs(headingErrorDeg) < HEADING_TOLERANCE_DEG;

        boolean speedReady = spinUpShooter &&
                (Math.abs(currentMotorTps - targetMotorTps) < VELOCITY_TOLERANCE_TPS || !USE_SHOOTER_VELOCITY_PID);

        boolean distanceReady = (effectiveDistance >= MIN_SHOOT_DISTANCE_IN) &&
                (effectiveDistance <= MAX_SHOOT_DISTANCE_IN);

        boolean entryAngleReady = true;
        if (ENABLE_BASKET_ENTRY_CHECK) {
            double dx = robotX - activeBasket.x;
            double dy = robotY - activeBasket.y;
            double angleToRobotDeg = Math.toDegrees(Math.atan2(dy, dx));
            double angleDiff = Math.abs(normalizeRadians(Math.toRadians(angleToRobotDeg - activeBasket.openingDirectionDeg)));
            entryAngleReady = Math.toDegrees(angleDiff) <= BASKET_ENTRY_SECTOR_DEG;
        }

        double linearVel = Math.hypot(fieldVx, fieldVy);
        boolean sotmVelReady = (linearVel <= MAX_SOTM_LINEAR_VELOCITY_IN_PER_SEC) &&
                (Math.abs(fieldOmega) <= MAX_SOTM_ANGULAR_VELOCITY_RAD_PER_SEC);

        readyToShoot = headingReady && speedReady && distanceReady && entryAngleReady && sotmVelReady;
    }

    /**
     * Checks if the shooter system is aligned, spun up, in range, and ready to fire.
     */
    public boolean isReadyToShoot() {
        return readyToShoot;
    }

    /**
     * Modular future hook for updating valid shootable baskets via Limelight3A vision.
     */
    public void updateValidBasketsFromLimelight(Limelight3A limelight) {
        if (limelight == null) return;
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            // Limelight 3A vision pipeline logic hook
            // Sets active shootable basket based on visual detection status
            activeBasket.setShootable(true);
        }
    }

    /**
     * Sets the shootable status of a target basket.
     */
    public void setBasketShootable(BasketTarget basket, boolean shootable) {
        basket.setShootable(shootable);
    }

    public void setActiveBasket(BasketTarget basket) {
        if (basket != null) {
            this.activeBasket = basket;
        }
    }

    public BasketTarget getActiveBasket() {
        return activeBasket;
    }

    /**
     * FTC Dashboard canvas helper to convert +X forward / +Y left field coords to +X Up / +Y Left rendering coords.
     */
    private double toDashX(double fieldY) {
        return fieldY - 72.0;
    }
    private double toDashY(double fieldX) {
        return 72.0 - fieldX;
    }

    /**
     * Telemetry stream & FTC Dashboard Field Overlay Visualization.
     */
    public void sendTelemetry(Telemetry telemetry) {
        // Send driver metrics to Driver Station / active multiple telemetry
        telemetry.addData("--- BioBuzz Shooter Status ---", readyToShoot ? "READY TO SHOOT! [OK]" : "ALIGNING / SPINNING UP...");
        telemetry.addData("Auto-Aim Heading Lock", autoAimLockActive ? "ENABLED [LOCK]" : "MANUAL DRIVING");
        telemetry.addData("Sample Type", currentSampleType.name());
        telemetry.addData("Robot Pose (in, deg)", "X: %.2f, Y: %.2f, H: %.2f°", robotX, robotY, Math.toDegrees(robotHeadingRad));
        telemetry.addData("Shooter Global Pose (in)", "X: %.2f, Y: %.2f", shooterX, shooterY);
        telemetry.addData("Virtual Basket Target (in)", "X: %.2f, Y: %.2f", virtualBasketX, virtualBasketY);
        telemetry.addData("Effective Dist / TOF", "Dist: %.2f in, TOF: %.3f s", effectiveDistance, timeOfFlight);
        telemetry.addData("Heading Error (deg)", "%.2f° (Tol: %.1f°)", headingErrorDeg, HEADING_TOLERANCE_DEG);
        telemetry.addData("Auto-Aim Rx Command", "%.3f", autoAimRx);
        telemetry.addData("Shooter Velocity (TPS)", "Target: %.1f, Current: %.1f", targetMotorTps, currentMotorTps);

        // Bundle everything for FTC Dashboard to prevent flickering
        FtcDashboard dashboard = FtcDashboard.getInstance();
        TelemetryPacket packet = new TelemetryPacket();
        
        // Put variables for graphing
        packet.put("Heading Error Deg", headingErrorDeg);
        packet.put("Shooter Target TPS", targetMotorTps);
        packet.put("Shooter Current TPS", currentMotorTps);
        packet.put("AutoAim RX", autoAimRx);
        packet.put("Effective Distance", effectiveDistance);
        
        // Render Field Overlay on FTC Dashboard
        packet.fieldOverlay().setStrokeWidth(1);

        // Draw Field Perimeter (144x144 in -> centered at 0,0)
        packet.fieldOverlay().setStroke("#888888");
        packet.fieldOverlay().strokeRect(-72, -72, 144, 144);

        // Draw Target Basket (RED_RIGHT at 84, 60 -> Dash: -12, -12)
        packet.fieldOverlay().setStroke("#FF0000");
        packet.fieldOverlay().strokeCircle(toDashX(activeBasket.y), toDashY(activeBasket.x), 6.0);

        // Draw Virtual SOTM Basket Crosshair
        packet.fieldOverlay().setStroke("#00FF00");
        double dVirtX = toDashX(virtualBasketY);
        double dVirtY = toDashY(virtualBasketX);
        packet.fieldOverlay().strokeCircle(dVirtX, dVirtY, 3.0);
        packet.fieldOverlay().strokeLine(dVirtX - 4, dVirtY, dVirtX + 4, dVirtY);
        packet.fieldOverlay().strokeLine(dVirtX, dVirtY - 4, dVirtX, dVirtY + 4);

        // Draw Robot Body (18x18 in box centered at robot position)
        packet.fieldOverlay().setStroke("#0088FF");
        double halfBox = 9.0;
        double sinR = Math.sin(robotHeadingRad);
        double cosR = Math.cos(robotHeadingRad);
        // Note: swap x/y for dash transform
        double[] xCorners = new double[]{
                toDashX(robotY + (halfBox * sinR + halfBox * cosR)),
                toDashX(robotY + (-halfBox * sinR + halfBox * cosR)),
                toDashX(robotY + (-halfBox * sinR - halfBox * cosR)),
                toDashX(robotY + (halfBox * sinR - halfBox * cosR))
        };
        double[] yCorners = new double[]{
                toDashY(robotX + (halfBox * cosR - halfBox * sinR)),
                toDashY(robotX + (-halfBox * cosR - halfBox * sinR)),
                toDashY(robotX + (-halfBox * cosR + halfBox * sinR)),
                toDashY(robotX + (halfBox * cosR + halfBox * sinR))
        };
        packet.fieldOverlay().strokePolygon(xCorners, yCorners);

        // Draw Robot Heading Vector
        double headX = robotX + 16.0 * Math.cos(robotHeadingRad);
        double headY = robotY + 16.0 * Math.sin(robotHeadingRad);
        packet.fieldOverlay().strokeLine(toDashX(robotY), toDashY(robotX), toDashX(headY), toDashY(headX));
        packet.fieldOverlay().fillCircle(toDashX(robotY), toDashY(robotX), 2.0);

        // Draw Forward Aiming Ray to Target
        packet.fieldOverlay().setStroke("#FFFF00");
        packet.fieldOverlay().strokeLine(toDashX(shooterY), toDashY(shooterX), dVirtX, dVirtY);

        dashboard.sendTelemetryPacket(packet);
    }
}
