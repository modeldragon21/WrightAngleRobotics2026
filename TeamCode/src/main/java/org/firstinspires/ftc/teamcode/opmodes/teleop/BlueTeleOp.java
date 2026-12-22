package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled
@TeleOp(name = "BlueTeleOp", group = "Comp")
public class BlueTeleOp extends OpMode {
    private final MainTeleOp teleOp = new MainTeleOp();
    private final Pose blueStartPose = new Pose(130, 45, Math.toRadians(180));

    @Override
    public void init(){
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        teleOp.hardwareMap = hardwareMap;
        teleOp.gamepad1 = gamepad1;
        teleOp.gamepad2 = gamepad2;
        teleOp.telemetry = telemetry;
        teleOp.alliance = "blue";
        teleOp.startPose = blueStartPose;
        teleOp.headingOffset = 180;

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