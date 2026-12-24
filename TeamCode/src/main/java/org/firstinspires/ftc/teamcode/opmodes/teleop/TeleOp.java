package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

@Disabled
@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name = "TeleOp", group = "TeleOp")
public class TeleOp extends OpMode {
    private final MainTeleOp teleOp = new MainTeleOp();
    private final Pose redStartPose = new Pose(10, 95, Math.toRadians(0)); //solo auto end: 10, 95, 0 -- park auto end: 10, 118, 0

    @Override
    public void init(){
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        teleOp.hardwareMap = hardwareMap;
        teleOp.gamepad1 = gamepad1;
        teleOp.gamepad2 = gamepad2;
        teleOp.telemetry = telemetry;
        teleOp.alliance = "red";
        teleOp.defaultStartPose = redStartPose;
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