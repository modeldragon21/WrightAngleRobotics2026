package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.config.CompBot2026Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class MainTeleOp extends OpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;
    private final CompBot2026Config.Field field = CompBot2026Config.field;
    private Follower follower;
    public Pose startPose;
    public double headingOffset;
    private double speedMulti = 1;
    private double targetX;
    private double targetY;
    private boolean isTracking;
    private double deltaX;
    private double deltaY;
    private double distToTarget;
    private double angleToTarget;
    private String currentTarget = "None";
    public String alliance;

    @Override
    public void init(){
        Scheduler.reset();

        hardware.initializeHardware(hardwareMap, false);

        follower = Constants.create(hardwareMap);

        follower.setPose(startPose);

        /*
        if (OpModeStorage.poseStored){
            follower.setPose(OpModeStorage.autonomousEndPose);
        }
        else{
            follower.setPose(startPose);
        }
        */

        follower.update();

        Scheduler.schedule(commands.resetBot);
        Scheduler.execute();

        Scheduler.schedule(commands.setHoodPosition(0.713));
        Scheduler.execute();

        commands.targetRPM = 1040;

        telemetry.addLine("Initialized!");
    }

    @Override
    public void loop(){
        //get drive input
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * speedMulti,
                -gamepad1.left_stick_x * speedMulti,
                -gamepad1.right_stick_x * speedMulti,
                follower.pose().heading() + Math.toRadians(headingOffset)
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
            Scheduler.schedule(commands.stopIntakeLoader);
        }

        //flower intake
        if (gamepad1.aWasPressed()){
            if (Math.abs(hardware.flowerIntake.getPosition() - hardware.flowerIntakeRaisedPosition) < 0.05){
                Scheduler.schedule(commands.lowerFlowerIntake);
            }
            else{
                Scheduler.schedule(commands.raiseFlowerIntake);
            }
        }

        if (alliance.equals("blue")){
            //figure out target (blue)
            if (robotPose.y() < 50){
                targetX = field.blueTargetLowerX;
                targetY = field.blueTargetLowerY;
                //hardware.limelight.pipelineSwitch(2);
                currentTarget = "Blue Lower";
                isTracking = true;
            }
            else if (robotPose.y() > 91){
                targetX = field.blueTargetUpperX;
                targetY = field.blueTargetUpperY;
                //hardware.limelight.pipelineSwitch(3);
                currentTarget = "Blue Upper";
                isTracking = true;
            }
            else{
                currentTarget = "None";
                isTracking = false;
            }
        }
        else{
            //figure out target (red)
            if (robotPose.y() < 50){
                targetX = field.redTargetLowerX;
                targetY = field.redTargetLowerY;
                //hardware.limelight.pipelineSwitch(0);
                currentTarget = "Red Lower";
                isTracking = true;
            }
            else if (robotPose.y() > 91){
                targetX = field.redTargetUpperX;
                targetY = field.redTargetUpperY;
                //hardware.limelight.pipelineSwitch(1);
                currentTarget = "Red Upper";
                isTracking = true;
            }
            else{
                currentTarget = "None";
                isTracking = false;
            }
        }

        double xVel = follower.velocity().vx;
        double yVel = follower.velocity().vy;

        //if tracking, update values
        if (isTracking){
            deltaX = (targetX - (0.75 * xVel)) - robotPose.x();
            deltaY = (targetY - (0.75 * yVel)) - robotPose.y();
            distToTarget = Math.sqrt((deltaX * deltaX) + (deltaY * deltaY));
            angleToTarget = Math.toDegrees(Math.atan2(deltaY, deltaX));

            commands.aimTurret(angleToTarget, robotPose.heading());
            //commands.setFlywheelAndHood(distToTarget);

            //start shoot routine if right trigger was pressed
            if (gamepad2.rightTriggerWasPressed()){
                Scheduler.schedule(commands.teleOpShootRoutine);
            }
        }

        //if right trigger is no longer held, stop shoot routine
        if (commands.shootRoutineActive && gamepad2.right_trigger == 0){
            Scheduler.cancel(commands.teleOpShootRoutine);
            Scheduler.schedule(commands.stopShootRoutine);
        }

        //adjust RPM on the fly
        if (gamepad2.dpadUpWasPressed()){
            commands.rpmOffset += 20;
        }
        if (gamepad2.dpadDownWasPressed()){
            commands.rpmOffset -= 20;
        }

        if (gamepad2.dpad_left){
            hardware.hood.setPosition(hardware.hood.getPosition() - 0.001);
        }
        if (gamepad2.dpad_right){
            hardware.hood.setPosition(hardware.hood.getPosition() + 0.001);
        }

        Scheduler.execute(); //update scheduler

        //update telemetry
        telemetry.addLine("Robot Data");
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", robotPose.heading());
        telemetry.addData("X Velocity", xVel);
        telemetry.addData("Y Velocity", yVel);
        telemetry.addData("Alliance", alliance);
        telemetry.addLine();
        telemetry.addLine("Targeting Data");
        telemetry.addData("Current Target", currentTarget);
        telemetry.addData("Distance to Target", distToTarget);
        telemetry.addData("Angle to Target", angleToTarget);
        telemetry.addLine();
        telemetry.addLine("Shooter Data");
        telemetry.addData("Flywheel Target RPM", commands.targetRPM);
        telemetry.addData("RPM Offset", commands.rpmOffset);
        telemetry.addData("Total Target RPM", commands.targetRPM + commands.rpmOffset);
        telemetry.addData("Flywheel Actual RPM", hardware.flywheel.getVelocity());
        telemetry.addData("Flywheel Power", hardware.flywheel.getPower());
        telemetry.addData("Hood Position", hardware.hood.getPosition());
    }

    @Override
    public void stop(){
        OpModeStorage.autonomousEndPose = null;
        OpModeStorage.poseStored = false;
    }
}