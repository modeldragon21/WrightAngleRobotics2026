package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

@Disabled
@TeleOp(name = "AprilTagTest", group = "Tuners")
public class AprilTagTest extends OpMode {
    private Limelight3A limelight;
    private IMU imu;

    @Override
    public void init(){
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);

        imu = hardwareMap.get(IMU.class, "imu");
        RevHubOrientationOnRobot revHubOrientationOnRobot = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        );
        imu.initialize(new IMU.Parameters(revHubOrientationOnRobot));
    }

    @Override
    public void start(){
        limelight.start();
    }

    @Override
    public void loop() {
        telemetry.addData("Current Pipeline", limelight.getStatus().getPipelineIndex());

        LLResult llResult = limelight.getLatestResult();
        if (llResult != null && llResult.isValid()) {
            for (LLResultTypes.FiducialResult fiducial : llResult.getFiducialResults()) {
                int tagId = fiducial.getFiducialId();
                double x = fiducial.getTargetXDegrees();
                double y = fiducial.getTargetYDegrees();

                telemetry.addData("Detected Tag ID", tagId);
                telemetry.addData("Tag Position", "%.1f, %.1f", x, y);
            }
        }

        if (gamepad1.dpadUpWasPressed()){
            limelight.pipelineSwitch(limelight.getStatus().getPipelineIndex() + 1);
        }
        if (gamepad1.dpadDownWasPressed()){
            limelight.pipelineSwitch(limelight.getStatus().getPipelineIndex() - 1);
        }
    }
}
