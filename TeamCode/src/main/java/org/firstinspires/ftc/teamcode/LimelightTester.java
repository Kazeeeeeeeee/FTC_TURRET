package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

@TeleOp(name = "Limelight Tester", group = "Test")
public class LimelightTester extends OpMode {
    Limelight3A camera;
    IMU imu;
    @Override
    public void init(){
        camera = hardwareMap.get(Limelight3A.class, "limelight");
        camera.pipelineSwitch(8);
        imu = hardwareMap.get(IMU.class, "imu");
        // Use the same hub mounting as MecanumDrive so MegaTag2 receives the correct robot yaw
        RevHubOrientationOnRobot revHubOrientationOnRobot = new RevHubOrientationOnRobot(
                MecanumDrive.PARAMS.logoFacingDirection, MecanumDrive.PARAMS.usbFacingDirection);
        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));
    }

    @Override
    public void start(){
        camera.start();
    }
    @Override
    public void loop(){
        YawPitchRollAngles orientations = imu.getRobotYawPitchRollAngles();
        camera.updateRobotOrientation(orientations.getYaw());
        LLResult llResult = camera.getLatestResult();
        if(llResult != null && llResult.isValid()){
            Pose3D botPose = llResult.getBotpose_MT2();
            telemetry.addData("Tx ", llResult.getTx());
            telemetry.addData("Ty ", llResult.getTy());
            telemetry.addData("Ta ", llResult.getTa());
            telemetry.addData("TagID ",llResult.getFiducialResults());
        }
    }

    @Override
    public void stop() {
        if (camera != null) {
            camera.stop();
        }
    }
}