package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import java.util.Objects;

@Config
public final class PinpointLocalizer implements Localizer {
    public static class Params {
        public double parYTicks = 0.0; // y position of the parallel encoder (in tick units)
        public double perpXTicks = 0.0; // x position of the perpendicular encoder (in tick units)
    }

    public static Params PARAMS = new Params();

    public final GoBildaPinpointDriver driver;
    public final GoBildaPinpointDriver.EncoderDirection initialParDirection, initialPerpDirection;

    private Pose2d txWorldPinpoint;
    private Pose2d txPinpointRobot = new Pose2d(0, 0, 0);

    public PinpointLocalizer(HardwareMap hardwareMap, double inPerTick, Pose2d initialPose) {
        // TODO: make sure your config has a Pinpoint device with this name
        //   see https://ftc-docs.firstinspires.org/en/latest/hardware_and_software_configuration/configuring/index.html
        driver = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        double mmPerTick = inPerTick * 25.4;
        driver.setEncoderResolution(1 / mmPerTick, DistanceUnit.MM);
        // BioBuzz specific overrides for pinpoint (sourced from AutoAimShooter @Config)
        driver.setOffsets(
                DistanceUnit.INCH.toMm(AutoAimShooter.X_POD_OFFSET_IN),
                DistanceUnit.INCH.toMm(AutoAimShooter.Y_POD_OFFSET_IN),
                DistanceUnit.MM
        );

        // TODO: reverse encoder directions if needed
        initialParDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;
        initialPerpDirection = GoBildaPinpointDriver.EncoderDirection.FORWARD;

        driver.setEncoderDirections(initialParDirection, initialPerpDirection);

        driver.resetPosAndIMU();

        txWorldPinpoint = initialPose;
    }

    @Override
    public void setPose(Pose2d pose) {
        txWorldPinpoint = pose.times(txPinpointRobot.inverse());
    }

    @Override
    public Pose2d getPose() {
        return txWorldPinpoint.times(txPinpointRobot);
    }

    public GoBildaPinpointDriver.DeviceStatus getDeviceStatus() {
        return driver.getDeviceStatus();
    }

    @Override
    public PoseVelocity2d update() {
        driver.update();
        if (Objects.requireNonNull(driver.getDeviceStatus()) == GoBildaPinpointDriver.DeviceStatus.READY) {
            double posX = driver.getPosX(DistanceUnit.INCH);
            double posY = driver.getPosY(DistanceUnit.INCH);
            double heading = driver.getHeading(UnnormalizedAngleUnit.RADIANS);
            double velX = driver.getVelX(DistanceUnit.INCH);
            double velY = driver.getVelY(DistanceUnit.INCH);
            double headingVel = driver.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);

            if (Double.isFinite(posX) && Double.isFinite(posY) && Double.isFinite(heading)) {
                txPinpointRobot = new Pose2d(posX, posY, heading);
            }
            if (Double.isFinite(velX) && Double.isFinite(velY) && Double.isFinite(headingVel)) {
                Vector2d worldVelocity = new Vector2d(velX, velY);
                Vector2d robotVelocity = Rotation2d.fromDouble(-txPinpointRobot.heading.log()).times(worldVelocity);
                return new PoseVelocity2d(robotVelocity, headingVel);
            }
        }
        return new PoseVelocity2d(new Vector2d(0, 0), 0);
    }
}
