package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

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
        RED_RIGHT(60.0, 84.0, 56.0, 180.0, true),   // Opening faces Right (-X = 180°)
        RED_LEFT(60.0, 60.0, 56.0, 0.0, false),     // Opening faces Left (+X = 0°)
        BLUE_RIGHT(84.0, 84.0, 56.0, 180.0, false),
        BLUE_LEFT(84.0, 60.0, 56.0, 0.0, false);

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

    // 1. Initial Robot Pose (Top-Right Origin (0,0), +X = Left 0°, +Y = Down +90°)
    public static double INIT_ROBOT_X = 6.0;
    public static double INIT_ROBOT_Y = 113.8;
    public static double INIT_ROBOT_HEADING_DEG = 0.0; // Facing Left (+X)

    // 2. Odometry Parameters (goBILDA Pinpoint — PushTest resolution strictly locked)
    public static double ODOMETRY_INCHES_PER_TICK = 40.0 / 23919.0; // PushTest measured: 0.00167231071 in/tick
    public static double X_POD_OFFSET_IN = 1.67;   // Odo Pod <2> (X-Pod): 1.67 in (42.40 mm) Left of chassis center
    public static double Y_POD_OFFSET_IN = 2.46;   // Odo Pod <1> (Y-Pod): 2.46 in (62.40 mm) Forward of chassis center

    // 3. Fixed Shooter Mechanical Parameters (Extracted from main bot v2.3mf CAD)
    public static double SHOOTER_OFFSET_FORWARD_IN = 1.42; // Turret/Shooter pivot is 1.417 in (36.00 mm) forward of chassis center
    public static double SHOOTER_OFFSET_LEFT_IN = 0.00;    // Laterally centered (-0.008 in / -0.20 mm)
    public static double ROLLER_RADIUS_IN = 1.89;          // goBILDA 96mm Rhino Wheel (48.00 mm = 1.8898 in radius)
    public static double SHOOTER_GEAR_RATIO = 1.0;         // Direct drive 1:1
    public static double SHOOTER_RELEASE_HEIGHT_IN = 11.82;// Ball center height at Part 6 ramp exit (ramp top 11.29", axle 11.54", wheel top 13.43")
    public static double LAUNCH_ANGLE_DEG = 67.0;          // Part 6 launch ramp exit angle (67.00° above horizontal)
    public static double SHOOTER_MOTOR_TICKS_PER_REV = 28.0; // HD Hex / Yellowjacket 1:1 encoder ticks
    public static double G_IN_PER_SEC2 = 386.09;           // Acceleration of gravity (in/s^2)

    // 4. Ballistics & Dual-Sample Tuning
    public static boolean USE_PHYSICS_MODEL = true;
    public static double SMALL_SAMPLE_SLIP_FACTOR = 0.85;  // Small sample slip coefficient
    public static double LARGE_SAMPLE_SLIP_FACTOR = 0.78;  // Large sample slip coefficient
    public static boolean USE_SHOOTER_VELOCITY_PID = true;
    public static double MAX_SHOOTER_TPS = 2800.0;         // Open-loop scaling max TPS (~6000 RPM @ 28 TPR)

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
    public static double VELOCITY_TOLERANCE_TPS = 25.0;
    public static double MIN_SHOOT_DISTANCE_IN = 40.0;     // >= 2*deltaH/tan(67deg) (~37.5 in) so shot descends into basket
    public static double MAX_SHOOT_DISTANCE_IN = 120.0;
    public static boolean ENABLE_BASKET_ENTRY_CHECK = true;
    public static double BASKET_ENTRY_SECTOR_DEG = 75.0;
    public static double MAX_SOTM_LINEAR_VELOCITY_IN_PER_SEC = 60.0;
    public static double MAX_SOTM_ANGULAR_VELOCITY_RAD_PER_SEC = 3.0;

    // 8. Joystick & Drive Power Ramp Options
    public static double JOYSTICK_DEADBAND = 0.05;
    public static boolean FIELD_CENTRIC_WHEN_LOCKED = true;
    public static double DRIVER_VIEW_HEADING_OFFSET_DEG = -90.0; // Driver faces Up (-Y = -90° in Top-Right origin frame)
    public static double DRIVE_SLEW_RATE_PER_SEC = 8.0; // Smooth 0->1 ramp in 125ms to prevent 4-motor H-bridge brownout (<=0 disables)
    
    // 9. Shooter Velocity PIDF (kF = 32767 / MAX_SHOOTER_TPS for flywheel velocity control)
    public static double SHOOTER_kP = 2.0;
    public static double SHOOTER_kI = 0.0;
    public static double SHOOTER_kD = 0.0;
    public static double SHOOTER_kF = 11.7;

    // ==========================================
    // HARDWARE DEVICES
    // ==========================================
    public MecanumDrive drive;
    public DcMotorEx shooterMotor;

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
    private double virtualBasketX = 60.0;
    private double virtualBasketY = 84.0;
    private double effectiveDistance = 56.14;
    private double timeOfFlight = 0.3;

    // Aiming & Heading Control
    private double globalAimRad = 0.0;
    private double headingErrorRad = 0.0;
    private double headingErrorDeg = 0.0;
    private double autoAimRx = 0.0;

    // Cached Shooter PIDF coefficients to avoid redundant Lynx bus writes
    private double lastShooterKp = Double.NaN;
    private double lastShooterKi = Double.NaN;
    private double lastShooterKd = Double.NaN;
    private double lastShooterKf = Double.NaN;

    // Mecanum Power Outputs (commanded & slewed)
    private double frontLeftPower = 0.0;
    private double frontRightPower = 0.0;
    private double backLeftPower = 0.0;
    private double backRightPower = 0.0;
    private double slewedFL = 0.0;
    private double slewedFR = 0.0;
    private double slewedBL = 0.0;
    private double slewedBR = 0.0;
    private double lastSentFL = Double.NaN;
    private double lastSentFR = Double.NaN;
    private double lastSentBL = Double.NaN;
    private double lastSentBR = Double.NaN;
    private long lastUpdateNano = 0L;
    private long lastIdleShooterReadNano = 0L;
    private long lastDashboardSendNano = 0L;
    private boolean shooterCoastingIdle = false;

    // Shooter Controls & Readiness
    private double targetLaunchVelocityInPerSec = 0.0;
    private double targetMotorTps = 0.0;
    private double currentMotorTps = 0.0;
    private boolean autoAimLockActive = false;
    private boolean readyToShoot = false;
    private SampleType currentSampleType = SampleType.SMALL;

    /**
     * Normalizes an angle in radians to the range [-PI, PI].
     */
    public static double normalizeRadians(double radians) {
        while (radians > Math.PI) radians -= 2.0 * Math.PI;
        while (radians < -Math.PI) radians += 2.0 * Math.PI;
        return radians;
    }

    /**
     * Road Runner Center-Origin [-72, +72] to BioBuzz Top-Right Origin [0, 144] conversions
     */
    public static double rrToFieldX(double rrX) { return rrX + 72.0; }
    public static double rrToFieldY(double rrY) { return rrY + 72.0; }
    public static double fieldToRrX(double fieldX) { return fieldX - 72.0; }
    public static double fieldToRrY(double fieldY) { return fieldY - 72.0; }
    
    public static com.acmerobotics.roadrunner.Pose2d fieldToRrPose(double fieldX, double fieldY, double headingDeg) {
        return new com.acmerobotics.roadrunner.Pose2d(fieldToRrX(fieldX), fieldToRrY(fieldY), Math.toRadians(headingDeg));
    }

    /**
     * FTC Dashboard FieldOverlay mapping (Canvas origin at field center, +X = Up, +Y = Left)
     */
    private static double toDashX(double fieldY) { return 72.0 - fieldY; } // Up = +72, Down = -72
    private static double toDashY(double fieldX) { return fieldX - 72.0; } // Left = +72, Right = -72

    /**
     * Subsystem Initialization. Configures drive motors, shooter motor, and goBILDA Pinpoint driver.
     */
    public void init(HardwareMap hardwareMap, MecanumDrive drive) {
        this.drive = drive;
        
        // 2. Initialize Shooter Motor
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setPower(0.0);
        shooterCoastingIdle = true;
        lastUpdateNano = System.nanoTime();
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
        long nowNano = System.nanoTime();
        double dt = (lastUpdateNano == 0L) ? 0.02 : (nowNano - lastUpdateNano) * 1e-9;
        if (dt <= 0.0 || dt > 0.1) dt = 0.02;
        lastUpdateNano = nowNano;

        this.autoAimLockActive = autoAimLock;
        this.currentSampleType = sampleType;

        // ----------------------------------------------------
        // 1. Read Odometry & Low-Pass Filter Velocities via Road Runner
        // ----------------------------------------------------
        com.acmerobotics.roadrunner.PoseVelocity2d robotVel = drive.updatePoseEstimate();
        
        double nextRobotX = rrToFieldX(drive.localizer.getPose().position.x);
        double nextRobotY = rrToFieldY(drive.localizer.getPose().position.y);
        double nextHeadingRad = drive.localizer.getPose().heading.toDouble();
        if (Double.isFinite(nextRobotX) && Double.isFinite(nextRobotY) && Double.isFinite(nextHeadingRad)) {
            robotX = nextRobotX;
            robotY = nextRobotY;
            robotHeadingRad = nextHeadingRad;
        }
        
        // CRITICAL: robotVel is robot-centric. Rotate to field-centric
        double cosH = Math.cos(robotHeadingRad);
        double sinH = Math.sin(robotHeadingRad);
        
        double nextRawVx = robotVel.linearVel.x * cosH - robotVel.linearVel.y * sinH;
        double nextRawVy = robotVel.linearVel.x * sinH + robotVel.linearVel.y * cosH;
        double nextRawOmega = robotVel.angVel;

        if (Double.isFinite(nextRawVx) && Double.isFinite(nextRawVy) && Double.isFinite(nextRawOmega)) {
            rawVx = nextRawVx;
            rawVy = nextRawVy;
            rawOmega = nextRawOmega;

            // Exponential Moving Average (EMA) Filter
            fieldVx = VELOCITY_FILTER_ALPHA * rawVx + (1.0 - VELOCITY_FILTER_ALPHA) * fieldVx;
            fieldVy = VELOCITY_FILTER_ALPHA * rawVy + (1.0 - VELOCITY_FILTER_ALPHA) * fieldVy;
            fieldOmega = VELOCITY_FILTER_ALPHA * rawOmega + (1.0 - VELOCITY_FILTER_ALPHA) * fieldOmega;
        }

        // ----------------------------------------------------
        // 2. Rigid-Body Kinematics (Shooter Pivot Global Pose & Velocity)
        // ----------------------------------------------------
        double dx = SHOOTER_OFFSET_FORWARD_IN;
        double dy = SHOOTER_OFFSET_LEFT_IN;
        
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
        double launchAngleRad = Math.toRadians(LAUNCH_ANGLE_DEG);
        for (int step = 0; step < 3; step++) {
            double v0 = calculateTargetV0(effectiveDistance, targetBasket.z);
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

        // Compute final launch velocity & synchronized TOF for the converged effectiveDistance
        targetLaunchVelocityInPerSec = calculateTargetV0(effectiveDistance, targetBasket.z);
        double finalV0h = targetLaunchVelocityInPerSec * Math.cos(launchAngleRad);
        if (finalV0h > 1.0) {
            timeOfFlight = (effectiveDistance / finalV0h) * TOF_DRAG_SCALAR;
        }

        // ----------------------------------------------------
        // 4. Global Aim Angle & Heading PID Calculation
        // ----------------------------------------------------
        double relTargetX = virtualBasketX - predShooterX;
        double relTargetY = virtualBasketY - predShooterY;
        globalAimRad = Math.atan2(relTargetY, relTargetX);
        headingErrorRad = normalizeRadians(globalAimRad - predHeadingRad);
        headingErrorDeg = Math.toDegrees(headingErrorRad);

        // Analytical target angular velocity (rad/s) for SOTM strafe tracking
        double distSq = relTargetX * relTargetX + relTargetY * relTargetY;
        double targetAngularVel = (distSq > 1.0)
                ? (-relTargetX * shooterVy + relTargetY * shooterVx) / distSq
                : 0.0;

        if (Math.abs(headingErrorDeg) < HEADING_DEADBAND_DEG) {
            autoAimRx = 0.0;
        } else {
            double feedforward = Math.copySign(HEADING_kS, headingErrorRad);
            // Damp relative angular error rate (targetAngularVel - fieldOmega) so strafing doesn't fight tracking
            double rawPid = HEADING_kP * headingErrorRad + HEADING_kD * (targetAngularVel - fieldOmega) + feedforward;
            
            // Note: positive rx turns robot CW (decreasing heading).
            // Positive headingErrorRad requires CCW turn (negative rx).
            autoAimRx = -rawPid;
            if (INVERT_HEADING_RX) {
                autoAimRx = -autoAimRx;
            }
            
            // Clamp auto-aim rx output
            autoAimRx = Math.max(-MAX_AUTO_AIM_RX, Math.min(MAX_AUTO_AIM_RX, autoAimRx));
        }
        if (!Double.isFinite(autoAimRx)) {
            autoAimRx = 0.0;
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

        if (!Double.isFinite(frontLeftPower)) frontLeftPower = 0.0;
        if (!Double.isFinite(frontRightPower)) frontRightPower = 0.0;
        if (!Double.isFinite(backLeftPower)) backLeftPower = 0.0;
        if (!Double.isFinite(backRightPower)) backRightPower = 0.0;

        // Smooth slew-rate limiter prevents simultaneous 4-motor step-inrush voltage cliff
        if (DRIVE_SLEW_RATE_PER_SEC > 0.0) {
            double maxStep = DRIVE_SLEW_RATE_PER_SEC * dt;
            slewedFL = slewTowards(slewedFL, frontLeftPower, maxStep);
            slewedFR = slewTowards(slewedFR, frontRightPower, maxStep);
            slewedBL = slewTowards(slewedBL, backLeftPower, maxStep);
            slewedBR = slewTowards(slewedBR, backRightPower, maxStep);
        } else {
            slewedFL = frontLeftPower;
            slewedFR = frontRightPower;
            slewedBL = backLeftPower;
            slewedBR = backRightPower;
        }

        // Deduplicate Lynx bus motor writes against micro-float jitter
        lastSentFL = writeMotorPowerIfChanged(drive.frontLeft, slewedFL, lastSentFL);
        lastSentFR = writeMotorPowerIfChanged(drive.frontRight, slewedFR, lastSentFR);
        lastSentBL = writeMotorPowerIfChanged(drive.backLeft, slewedBL, lastSentBL);
        lastSentBR = writeMotorPowerIfChanged(drive.backRight, slewedBR, lastSentBR);

        // ----------------------------------------------------
        // 6. Shooter Ballistics & Motor Control
        // ----------------------------------------------------
        if (USE_PHYSICS_MODEL) {
            double slipFactor = (sampleType == SampleType.SMALL) ? SMALL_SAMPLE_SLIP_FACTOR : LARGE_SAMPLE_SLIP_FACTOR;
            double wheelCircumference = 2.0 * Math.PI * ROLLER_RADIUS_IN;
            double wheelRps = (targetLaunchVelocityInPerSec / wheelCircumference) / slipFactor;
            double targetMotorRps = wheelRps * SHOOTER_GEAR_RATIO;
            targetMotorTps = targetMotorRps * SHOOTER_MOTOR_TICKS_PER_REV;
        } else {
            targetMotorTps = getLutTps(sampleType, effectiveDistance);
        }

        // Poll Expansion Hub shooter encoder at full rate when spinning, or 5 Hz when idle to avoid RS485 bus flooding
        if (spinUpShooter || Math.abs(currentMotorTps) >= 5.0 || (nowNano - lastIdleShooterReadNano) >= 200_000_000L) {
            try {
                currentMotorTps = shooterMotor.getVelocity();
            } catch (Exception ignored) {
            }
            lastIdleShooterReadNano = nowNano;
        }

        try {
            if (spinUpShooter && targetMotorTps > 0.0) {
                shooterCoastingIdle = false;
                if (USE_SHOOTER_VELOCITY_PID) {
                    if (shooterMotor.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
                        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    }
                    if (SHOOTER_kP != lastShooterKp || SHOOTER_kI != lastShooterKi ||
                            SHOOTER_kD != lastShooterKd || SHOOTER_kF != lastShooterKf) {
                        shooterMotor.setVelocityPIDFCoefficients(SHOOTER_kP, SHOOTER_kI, SHOOTER_kD, SHOOTER_kF);
                        lastShooterKp = SHOOTER_kP;
                        lastShooterKi = SHOOTER_kI;
                        lastShooterKd = SHOOTER_kD;
                        lastShooterKf = SHOOTER_kF;
                    }
                    shooterMotor.setVelocity(targetMotorTps);
                } else {
                    if (shooterMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    }
                    double scaledPower = targetMotorTps / MAX_SHOOTER_TPS;
                    shooterMotor.setPower(Math.max(-1.0, Math.min(1.0, scaledPower)));
                }
            } else if (!shooterCoastingIdle) {
                // Switch to RUN_WITHOUT_ENCODER once so ZeroPowerBehavior.FLOAT lets the flywheel coast freely
                if (shooterMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                    shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                }
                shooterMotor.setPower(0.0);
                shooterCoastingIdle = true;
            }
        } catch (Exception ignored) {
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
     * Mode B: Empirical Lookup Table (LUT) for shooter motor TPS (calibrated to 28 TPR direct-drive baseline).
     */
    private double getLutTps(SampleType sampleType, double distIn) {
        if (sampleType == SampleType.SMALL) {
            // Empirical Small Sample Curve (Distance in inches -> Motor TPS)
            if (distIn <= 50.0) return 550.0;
            if (distIn >= 110.0) return 780.0;
            return 550.0 + (distIn - 50.0) * ((780.0 - 550.0) / (110.0 - 50.0));
        } else {
            // Empirical Large Sample Curve
            if (distIn <= 50.0) return 600.0;
            if (distIn >= 110.0) return 850.0;
            return 600.0 + (distIn - 50.0) * ((850.0 - 600.0) / (110.0 - 50.0));
        }
    }

    /**
     * Evaluates all readiness conditions to determine if sample can be launched safely.
     */
    private void evaluateReadiness(boolean spinUpShooter) {
        boolean basketReady = activeBasket != null && activeBasket.isShootable;

        boolean headingReady = Math.abs(headingErrorDeg) < HEADING_TOLERANCE_DEG;

        boolean speedReady = spinUpShooter && targetMotorTps > 0.0 &&
                (Math.abs(currentMotorTps - targetMotorTps) < VELOCITY_TOLERANCE_TPS || !USE_SHOOTER_VELOCITY_PID);

        boolean distanceReady = (effectiveDistance >= MIN_SHOOT_DISTANCE_IN) &&
                (effectiveDistance <= MAX_SHOOT_DISTANCE_IN);

        boolean entryAngleReady = true;
        if (ENABLE_BASKET_ENTRY_CHECK && activeBasket != null) {
            double dx = predShooterX - activeBasket.x;
            double dy = predShooterY - activeBasket.y;
            double angleToRobotDeg = Math.toDegrees(Math.atan2(dy, dx));
            double angleDiff = Math.abs(normalizeRadians(Math.toRadians(angleToRobotDeg - activeBasket.openingDirectionDeg)));
            entryAngleReady = Math.toDegrees(angleDiff) <= BASKET_ENTRY_SECTOR_DEG;
        }

        double linearVel = Math.hypot(fieldVx, fieldVy);
        boolean sotmVelReady = (linearVel <= MAX_SOTM_LINEAR_VELOCITY_IN_PER_SEC) &&
                (Math.abs(fieldOmega) <= MAX_SOTM_ANGULAR_VELOCITY_RAD_PER_SEC);

        readyToShoot = basketReady && headingReady && speedReady && distanceReady && entryAngleReady && sotmVelReady;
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

    private static double slewTowards(double current, double target, double maxStep) {
        double diff = target - current;
        if (Math.abs(diff) <= maxStep) {
            return target;
        }
        return current + Math.copySign(maxStep, diff);
    }

    private static double writeMotorPowerIfChanged(DcMotorEx motor, double targetPower, double lastSent) {
        double clipped = Math.max(-1.0, Math.min(1.0, targetPower));
        if (Math.abs(clipped) < 1e-4) {
            clipped = 0.0;
        }
        boolean mustWrite = Double.isNaN(lastSent)
                || (clipped == 0.0 && lastSent != 0.0)
                || (Math.abs(clipped) == 1.0 && lastSent != clipped)
                || (Math.abs(clipped - lastSent) >= 0.005);
        if (mustWrite) {
            motor.setPower(clipped);
            return clipped;
        }
        return lastSent;
    }

    /**
     * Stops all drive motors and lets the shooter flywheel coast down safely.
     */
    public void stop() {
        frontLeftPower = 0.0;
        frontRightPower = 0.0;
        backLeftPower = 0.0;
        backRightPower = 0.0;
        slewedFL = 0.0;
        slewedFR = 0.0;
        slewedBL = 0.0;
        slewedBR = 0.0;
        lastSentFL = 0.0;
        lastSentFR = 0.0;
        lastSentBL = 0.0;
        lastSentBR = 0.0;
        if (drive != null) {
            drive.frontLeft.setPower(0.0);
            drive.frontRight.setPower(0.0);
            drive.backLeft.setPower(0.0);
            drive.backRight.setPower(0.0);
        }
        if (shooterMotor != null) {
            if (shooterMotor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            shooterMotor.setPower(0.0);
            shooterCoastingIdle = true;
        }
    }

    public void sendTelemetry(Telemetry telemetry) {
        // Send driver metrics to Driver Station / active multiple telemetry
        telemetry.addData("--- BioBuzz Shooter Status ---", readyToShoot ? "READY TO SHOOT! [OK]" : "ALIGNING / SPINNING UP...");
        telemetry.addData("Auto-Aim Heading Lock", autoAimLockActive ? "ENABLED [LOCK]" : "MANUAL DRIVING");
        telemetry.addData("Wheel Powers (FL/FR/BL/BR)", "%.2f / %.2f / %.2f / %.2f",
                slewedFL, slewedFR, slewedBL, slewedBR);
        telemetry.addData("Sample Type", currentSampleType.name());
        telemetry.addData("Robot Pose (in, deg)", "X: %.2f, Y: %.2f, H: %.2f°", robotX, robotY, Math.toDegrees(robotHeadingRad));
        telemetry.addData("Shooter Global Pose (in)", "X: %.2f, Y: %.2f", shooterX, shooterY);
        telemetry.addData("Virtual Basket Target (in)", "X: %.2f, Y: %.2f", virtualBasketX, virtualBasketY);
        telemetry.addData("Effective Dist / TOF", "Dist: %.2f in, TOF: %.3f s", effectiveDistance, timeOfFlight);
        telemetry.addData("Heading Error (deg)", "%.2f° (Tol: %.1f°)", headingErrorDeg, HEADING_TOLERANCE_DEG);
        telemetry.addData("Auto-Aim Rx Command", "%.3f", autoAimRx);
        telemetry.addData("Shooter Velocity (TPS)", "Target: %.1f, Current: %.1f", targetMotorTps, currentMotorTps);

        // Throttle FTC Dashboard packets to 25 Hz (40 ms) to avoid flooding CPU / Wi-Fi / GC
        long nowNano = System.nanoTime();
        if (lastDashboardSendNano != 0L && (nowNano - lastDashboardSendNano) < 40_000_000L) {
            return;
        }
        lastDashboardSendNano = nowNano;

        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard == null) return;
        TelemetryPacket packet = new TelemetryPacket();
        
        // Put variables for graphing
        packet.put("Heading Error Deg", headingErrorDeg);
        packet.put("Shooter Target TPS", targetMotorTps);
        packet.put("Shooter Current TPS", currentMotorTps);
        packet.put("AutoAim RX", autoAimRx);
        packet.put("Effective Distance", effectiveDistance);
        
        // Render Field Overlay on FTC Dashboard (Canvas +X = Up, +Y = Left)
        packet.fieldOverlay().setStrokeWidth(1);

        // Draw Field Perimeter (144x144 in -> centered at 0,0)
        packet.fieldOverlay().setStroke("#888888");
        packet.fieldOverlay().strokeRect(-72, -72, 144, 144);

        // Draw Target Basket
        packet.fieldOverlay().setStroke("#FF0000");
        packet.fieldOverlay().strokeCircle(toDashX(activeBasket.y), toDashY(activeBasket.x), 6.0);

        // Draw Virtual SOTM Basket Crosshair
        packet.fieldOverlay().setStroke("#00FF00");
        double dashVirtX = toDashX(virtualBasketY);
        double dashVirtY = toDashY(virtualBasketX);
        packet.fieldOverlay().strokeCircle(dashVirtX, dashVirtY, 3.0);
        packet.fieldOverlay().strokeLine(dashVirtX - 4, dashVirtY, dashVirtX + 4, dashVirtY);
        packet.fieldOverlay().strokeLine(dashVirtX, dashVirtY - 4, dashVirtX, dashVirtY + 4);

        // Draw Robot Body (18x18 in box computed in field coordinates, then mapped to Dashboard canvas)
        packet.fieldOverlay().setStroke("#0088FF");
        double halfBox = 9.0;
        double sinR = Math.sin(robotHeadingRad);
        double cosR = Math.cos(robotHeadingRad);
        double[] fieldXCorners = new double[]{
                robotX + (halfBox * cosR - halfBox * sinR),
                robotX + (-halfBox * cosR - halfBox * sinR),
                robotX + (-halfBox * cosR + halfBox * sinR),
                robotX + (halfBox * cosR + halfBox * sinR)
        };
        double[] fieldYCorners = new double[]{
                robotY + (halfBox * sinR + halfBox * cosR),
                robotY + (-halfBox * sinR + halfBox * cosR),
                robotY + (-halfBox * sinR - halfBox * cosR),
                robotY + (halfBox * sinR - halfBox * cosR)
        };
        double[] dashXCorners = new double[4];
        double[] dashYCorners = new double[4];
        for (int i = 0; i < 4; i++) {
            dashXCorners[i] = toDashX(fieldYCorners[i]);
            dashYCorners[i] = toDashY(fieldXCorners[i]);
        }
        packet.fieldOverlay().strokePolygon(dashXCorners, dashYCorners);

        // Draw Robot Heading Vector
        double dashRobotX = toDashX(robotY);
        double dashRobotY = toDashY(robotX);
        double fieldHeadX = robotX + 16.0 * cosR;
        double fieldHeadY = robotY + 16.0 * sinR;
        packet.fieldOverlay().strokeLine(dashRobotX, dashRobotY, toDashX(fieldHeadY), toDashY(fieldHeadX));
        packet.fieldOverlay().fillCircle(dashRobotX, dashRobotY, 2.0);

        // Draw Forward Aiming Ray to Target
        packet.fieldOverlay().setStroke("#FFFF00");
        packet.fieldOverlay().strokeLine(toDashX(shooterY), toDashY(shooterX), dashVirtX, dashVirtY);

        dashboard.sendTelemetryPacket(packet);
    }
}
