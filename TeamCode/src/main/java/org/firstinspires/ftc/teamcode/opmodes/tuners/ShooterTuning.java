package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.CompBot2026Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "ShooterTuning", group = "Tuners")
public class ShooterTuning extends OpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;
    private final CompBot2026Config.Field field = CompBot2026Config.field;
    private Follower follower;
    public Pose startPose = new Pose(83.353, 7.957, Math.toRadians(180));
    public double headingOffset = -90;
    private double speedMulti = 1;
    private double targetX;
    private double targetY;
    private boolean isTracking;
    private double deltaX;
    private double deltaY;
    private double distToTarget;
    private double angleToTarget;
    private double turretPointOffset;
    private String currentTarget = "None";
    public String alliance = "red";

    @Override
    public void init(){
        Scheduler.reset();

        hardware.initializeHardware(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        follower.update();

        Scheduler.schedule(commands.resetBot);
        Scheduler.execute();

        Scheduler.schedule(commands.setHoodPosition(0.3));
        Scheduler.execute();

        commands.targetRPM = 1500;
        commands.rpmOffset = 0;
        commands.hoodOffset = 0;
        commands.turretOffset = 0;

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
        if (gamepad1.a){
            Scheduler.schedule(commands.startIntake);
            Scheduler.schedule(commands.closeBlocker);
        }
        else if (gamepad1.y){
            Scheduler.schedule(commands.reverseIntake);
            Scheduler.schedule(commands.reverseLoader);
            Scheduler.schedule(commands.openBlocker);
        }
        else if (!commands.shootRoutineActive){
            Scheduler.schedule(commands.stopIntake);
            Scheduler.schedule(commands.closeBlocker);
        }

        //toggle flywheel on / off
        if (gamepad1.leftBumperWasPressed()){
            if (commands.flywheelOn){
                Scheduler.cancel(commands.startFlywheel);
                Scheduler.cancel(commands.updateFlywheel);
                Scheduler.schedule(commands.stopFlywheel);
            }
            else{
                Scheduler.schedule(commands.startFlywheel);
            }
        }

        //if right trigger is not held, stop shoot routine
        if (commands.shootRoutineActive && gamepad1.right_trigger == 0){
            Scheduler.cancel(commands.startShootRoutine);
            Scheduler.schedule(commands.stopShootRoutine);
            Scheduler.schedule(commands.stopLoader);
            commands.shootRoutineActive = false;
        }

        currentTarget = commands.getTarget(alliance, robotPose.y());

        if (currentTarget != null){
            if (currentTarget.equals("Blue Lower")){
                targetX = field.blueTargetLowerX;
                targetY = field.blueTargetLowerY;
                isTracking = true;
            }
            else if (currentTarget.equals("Blue Upper")){
                targetX = field.blueTargetUpperX;
                targetY = field.blueTargetUpperY;
                isTracking = true;
            }
            else if (currentTarget.equals("Red Lower")){
                targetX = field.redTargetLowerX;
                targetY = field.redTargetLowerY;
                isTracking = true;
            }
            else if (currentTarget.equals("Red Upper")){
                targetX = field.redTargetUpperX;
                targetY = field.redTargetUpperY;
                isTracking = true;
            }
            else{
                isTracking = false;
            }
        }
        else{
            isTracking = false;
        }

        double xVel = follower.velocity().vx;
        double yVel = follower.velocity().vy;

        //if tracking, update values
        if (isTracking){
            turretPointOffset = (2 * Math.sin(robotPose.heading())) - (2 * Math.signum(70.75 - robotPose.y()));
            deltaX = (targetX - (0.8 * xVel)) - robotPose.x();
            deltaY = (targetY - (0.8 * yVel)) - robotPose.y() + turretPointOffset;
            distToTarget = Math.sqrt(Math.pow(deltaX, 2) + Math.pow(deltaY, 2));
            angleToTarget = Math.toDegrees(Math.atan2(deltaY, deltaX));

            commands.aimTurret(commands.getTurretDegreeAngle(angleToTarget, Math.toDegrees(follower.pose().heading())));
            hardware.hood.setPosition(0.3 + commands.hoodOffset);
            //start shoot routine if right trigger was pressed
            if (gamepad1.rightTriggerWasPressed()){
                Scheduler.schedule(commands.startShootRoutine);
                Scheduler.schedule(commands.startLoader);
                commands.shootRoutineActive = true;
            }
        }

        if (gamepad1.dpadUpWasPressed()){
            commands.targetRPM += 10;
        }
        if (gamepad1.dpadDownWasPressed()){
            commands.targetRPM -= 10;
        }

        if (gamepad1.dpadLeftWasPressed()){
            commands.hoodOffset -= 0.005;
        }
        if (gamepad1.dpadRightWasPressed()){
            commands.hoodOffset += 0.005;
        }

        if (commands.flywheelOn){
            Scheduler.schedule(commands.updateFlywheel);
        }

        telemetry.addLine("Robot Data");
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Alliance", alliance);
        telemetry.addLine();
        telemetry.addLine("Targeting Data");
        telemetry.addData("Current Target", currentTarget);
        telemetry.addData("Distance to Target", distToTarget);
        telemetry.addData("Angle to Target", angleToTarget);
        telemetry.addData("Turret Point Offset", turretPointOffset);
        telemetry.addLine();
        telemetry.addLine("Shooter Data");
        telemetry.addData("Flywheel Target RPM", commands.targetRPM);
        telemetry.addData("Flywheel Actual RPM", hardware.flywheel.getVelocity());
        telemetry.addData("Hood Position", hardware.hood.getPosition());
    }
}
