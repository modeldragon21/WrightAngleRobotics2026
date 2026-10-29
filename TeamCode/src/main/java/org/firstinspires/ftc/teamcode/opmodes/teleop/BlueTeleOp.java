package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.CompBot2026Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "BlueTeleOp", group = "BlueTeleOp")
public class BlueTeleOp extends OpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;
    private final CompBot2026Config.Field field = CompBot2026Config.field;
    private Follower follower;
    private final Pose startPose = new Pose(88, 133.5, Math.toRadians(270)); //left side of bot 48 inches from blue garden side, facing towards blue hive
    private double speedMulti = 1;
    private double targetX;
    private double targetY;
    private boolean isTracking;
    private double deltaX;
    private double deltaY;
    private double distToTarget;
    private double angleToTarget;

    @Override
    public void init(){
        hardware.initializeHardware(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        Scheduler.schedule(commands.resetBot);
        Scheduler.execute();

        telemetry.addLine("Initialized!");
    }

    @Override
    public void loop(){
        //get drive input
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * speedMulti,
                -gamepad1.left_stick_x * speedMulti,
                -gamepad1.right_stick_x * speedMulti,
                follower.pose().heading() + Math.toRadians(180)
        );

        ManualDrive.driveOrHold(follower, powers); //send power to motors
        follower.update(); //update follower
        Pose robotPose = follower.pose(); //update current pose

        //slow mode
        if (gamepad1.right_bumper){
            speedMulti = 0.25;
        }
        else {
            speedMulti = 1.0;
        }

        //intake motor
        if (gamepad2.a){
            Scheduler.schedule(commands.startIntake);
        }
        else if (gamepad2.y){
            Scheduler.schedule(commands.reverseIntake);
        }
        else if (!commands.shootRoutineActive){
            Scheduler.schedule(commands.stopIntake);
        }

        //flower intake
        if (gamepad1.aWasPressed()){
            if (hardware.flowerIntake.getPosition() == hardware.flowerIntakeLoweredPosition){
                Scheduler.schedule(commands.raiseFlowerIntake);
            }
            else{
                Scheduler.schedule(commands.lowerFlowerIntake);
            }
        }

        //figure out target
        if (robotPose.y() < 50){
            targetX = field.blueTargetLowerX;
            targetY = field.blueTargetLowerY;
            isTracking = true;
        }
        else if (robotPose.y() > 91){
            targetX = field.blueTargetUpperX;
            targetY = field.blueTargetUpperY;
            isTracking = true;
        }
        else{
            isTracking = false;
        }

        //if tracking, update values
        if (isTracking){
            deltaX = targetX - robotPose.x();
            deltaY = targetY - robotPose.y();
            distToTarget = Math.sqrt((deltaX * deltaX) + (deltaY * deltaY));
            angleToTarget = Math.atan2(deltaY, deltaX);

            commands.setFlywheelAndHood(distToTarget);

            //shoot routine
            if (gamepad2.rightTriggerWasPressed()){
                Scheduler.schedule(commands.shootRoutine);
            }
        }

        Scheduler.execute(); //update scheduler

        //update telemetry
        telemetry.addLine("Robot Data");
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addLine();
        telemetry.addLine("Targeting Data");
        telemetry.addData("Distance to Target", distToTarget);
        telemetry.addData("Angle to Target", angleToTarget);
        telemetry.addLine();
        telemetry.addLine("Shooter Data");
        telemetry.addData("Flywheel Target RPM", commands.targetRPM);
        telemetry.addData("Flywheel Actual RPM", hardware.flywheel.getVelocity());
        telemetry.addData("Hood Position", hardware.hood.getPosition());
    }
}