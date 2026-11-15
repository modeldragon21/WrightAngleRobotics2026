package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "RedTeleOp", group = "Comp")
public class RedTeleOp extends OpMode {
    private final MainTeleOp teleOp = new MainTeleOp();
    private final Pose redStartPose = new Pose(12.5, 119.5, Math.toRadians(0)); //11.5, 94.5, 0

    @Override
    public void init(){
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        teleOp.hardwareMap = hardwareMap;
        teleOp.gamepad1 = gamepad1;
        teleOp.gamepad2 = gamepad2;
        teleOp.telemetry = telemetry;
        teleOp.alliance = "red";
        teleOp.startPose = redStartPose;
        teleOp.headingOffset = 0;

        teleOp.init();
    }

    @Override
    public void start(){
        teleOp.start();
    }

    @Override
    public void loop(){
        teleOp.loop();
    }

    @Override
    public void stop(){
        teleOp.stop();
    }
}