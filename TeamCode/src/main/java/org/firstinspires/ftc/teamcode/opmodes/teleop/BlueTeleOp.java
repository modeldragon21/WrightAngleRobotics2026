package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.CompBot2026Config;
import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "BlueTeleOp", group = "Comp")
public class BlueTeleOp extends OpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;
    private final CompBot2026Config.Field field = CompBot2026Config.field;
    private Follower follower;
    private final Pose startPose = new Pose(130, 47, Math.toRadians(180));
    private final Pose defaultComparePose = new Pose(-1,-1,0);
    private double speedMulti = 1;
    private double targetX;
    private double targetY;
    private boolean isTracking;
    private double deltaX;
    private double deltaY;
    private double distToTarget;
    private double angleToTarget;
    private String currentTarget = "None";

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

        commands.targetRPM = 1160;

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
            Scheduler.schedule(commands.stopIntakeLoader);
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
            currentTarget = "Blue Lower";
            isTracking = true;
        }
        else if (robotPose.y() > 91){
            targetX = field.blueTargetUpperX;
            targetY = field.blueTargetUpperY;
            currentTarget = "Blue Upper";
            isTracking = true;
        }
        else{
            currentTarget = "None";
            isTracking = false;
        }

        //if tracking, update values
        if (isTracking){
            deltaX = targetX - robotPose.x();
            deltaY = targetY - robotPose.y();
            distToTarget = Math.sqrt((deltaX * deltaX) + (deltaY * deltaY));
            angleToTarget = Math.atan2(deltaY, deltaX);

            //commands.setFlywheelAndHood(distToTarget);

            //start shoot routine if right trigger was pressed
            if (gamepad2.rightTriggerWasPressed()){
                Scheduler.schedule(commands.startShootRoutine);
            }
        }

        //if right trigger is no longer held, stop shoot routine
        if (commands.shootRoutineActive && gamepad2.right_trigger == 0){
            Scheduler.cancel(commands.startShootRoutine);
            Scheduler.schedule(commands.stopShootRoutine);
        }

        //adjust RPM on the fly
        if (gamepad2.dpadUpWasPressed()){
            commands.targetRPM += 20;
        }
        if (gamepad2.dpadDownWasPressed()){
            commands.targetRPM -= 20;
        }

        Scheduler.execute(); //update scheduler

        //update telemetry
        telemetry.addLine("Robot Data");
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", robotPose.heading());
        telemetry.addLine();
        telemetry.addLine("Targeting Data");
        telemetry.addData("Current Target", currentTarget);
        telemetry.addData("Distance to Target", distToTarget);
        telemetry.addData("Angle to Target", angleToTarget);
        telemetry.addLine();
        telemetry.addLine("Shooter Data");
        telemetry.addData("Flywheel Target RPM", commands.targetRPM);
        telemetry.addData("Flywheel Actual RPM", hardware.flywheel.getVelocity());
        telemetry.addData("Hood Position", hardware.hood.getPosition());
    }

    @Override
    public void stop(){
        OpModeStorage.autonomousEndPose = null;
        OpModeStorage.poseStored = false;
    }
}