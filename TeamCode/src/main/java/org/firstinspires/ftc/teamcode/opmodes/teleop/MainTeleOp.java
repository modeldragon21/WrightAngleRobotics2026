package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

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
    private double turretPointOffset;
    private String currentTarget = "None";
    public String alliance;
    private int distanceSensorCounter = 0;
    private boolean vibrated = false;
    private boolean flowerIntakeRaised = true;
    private boolean turretInDangerZone = false;

    @Override
    public void init(){
        Scheduler.reset();

        hardware.initializeHardware(hardwareMap);
        hardware.limelight.stop();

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

        Scheduler.schedule(commands.setHoodPosition(0.3));
        Scheduler.execute();

        commands.targetRPM = 1700;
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

        //relocalization
        if (gamepad1.b){
            if (gamepad1.dpadUpWasPressed()){
                if (alliance.equals("blue")){
                    follower.setPose(field.blueRelocalizePointUp);
                }
                else{
                    follower.setPose(field.redRelocalizePointUp);
                }
            }
            if (gamepad1.dpadLeftWasPressed()){
                if (alliance.equals("blue")){
                    follower.setPose(field.blueRelocalizePointLeft);
                }
                else{
                    follower.setPose(field.redRelocalizePointLeft);
                }
            }
            if (gamepad1.dpadDownWasPressed()){
                if (alliance.equals("blue")){
                    follower.setPose(field.blueRelocalizePointDown);
                }
                else{
                    follower.setPose(field.redRelocalizePointDown);
                }
            }
            if (gamepad1.dpadRightWasPressed()){
                if (alliance.equals("blue")){
                    follower.setPose(field.blueRelocalizePointRight);
                }
                else{
                    follower.setPose(field.redRelocalizePointRight);
                }
            }
        }

        //flower intake
        if (gamepad1.aWasPressed()){
            if (flowerIntakeRaised){
                Scheduler.cancel(commands.raiseFlowerIntake);
                Scheduler.schedule(commands.lowerFlowerIntake);
                flowerIntakeRaised = false;
            }
            else{
                Scheduler.cancel(commands.lowerFlowerIntake);
                Scheduler.schedule(commands.raiseFlowerIntake);
                flowerIntakeRaised = true;
            }
        }

        if (gamepad1.yWasPressed()){
            commands.turretOffset = 0;

            if (alliance.equals("red")){
                follower.setPose(new Pose (follower.pose().x(), follower.pose().y(), Math.toDegrees(0)));
            }
            else{
                follower.setPose(new Pose (follower.pose().x(), follower.pose().y(), Math.toDegrees(180)));
            }
        }

        //intake motor
        if (gamepad2.a){
            Scheduler.schedule(commands.startIntake);
            Scheduler.schedule(commands.stopLoader);
            Scheduler.schedule(commands.closeBlocker);
        }
        else if (gamepad2.y){
            Scheduler.schedule(commands.reverseIntake);
            Scheduler.schedule(commands.reverseLoader);
            Scheduler.schedule(commands.openBlocker);
        }
        else if (!commands.shootRoutineActive){
            Scheduler.schedule(commands.stopIntake);
            Scheduler.schedule(commands.stopLoader);
            Scheduler.schedule(commands.closeBlocker);
        }

        //toggle flywheel on / off
        if (gamepad2.leftBumperWasPressed()){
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
        if (commands.shootRoutineActive && gamepad2.right_trigger == 0){
            Scheduler.cancel(commands.startShootRoutine);
            Scheduler.schedule(commands.stopShootRoutine);
        }

        //adjust RPM offset
        if (gamepad2.dpadUpWasPressed()){
            commands.rpmOffset += 10;
        }
        if (gamepad2.dpadDownWasPressed()){
            commands.rpmOffset -= 10;
        }

        //adjust turret aim offset (in case of skipping)
        if (gamepad2.dpad_left){
            commands.turretOffset -= 1;
        }
        if (gamepad2.dpad_right){
            commands.turretOffset += 1;
        }

        //adjust hood
        if (gamepad2.left_stick_y > 0.8){
            commands.hoodOffset += 0.005;
        }
        if (gamepad2.left_stick_y < -0.8){
            commands.hoodOffset -= 0.005;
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
            deltaX = (targetX - (0.65 * xVel)) - robotPose.x();
            deltaY = (targetY - (0.65 * yVel)) - robotPose.y() + turretPointOffset;
            distToTarget = Math.sqrt(Math.pow(deltaX, 2) + Math.pow(deltaY, 2));
            angleToTarget = Math.toDegrees(Math.atan2(deltaY, deltaX));

            //start shoot routine if right trigger was pressed
            if (gamepad2.rightTriggerWasPressed()){
                Scheduler.schedule(commands.startShootRoutine);
            }
        }

        //if flywheel is on, aim and set flywheel
        if (commands.flywheelOn){
            double turretAngleDeg = commands.getTurretDegreeAngle(angleToTarget, Math.toDegrees(robotPose.heading()));

            if (turretAngleDeg > 340){
                turretAngleDeg = 340;
                turretInDangerZone = true;
            }
            else if (turretAngleDeg < 15){
                turretAngleDeg = 15;
                turretInDangerZone = true;
            }
            else{
                turretInDangerZone = false;
            }

            commands.aimTurret(turretAngleDeg);
            commands.setFlywheelAndHood(distToTarget);
            commands.targetRPM += (((follower.velocity().vx) + follower.velocity().vy) / 2);
            Scheduler.schedule(commands.updateFlywheel);

            gamepad2.rumble(100);
        }

        //update light & gamepad 1 rumble (when intake full)
        if (Math.abs((commands.targetRPM + commands.rpmOffset) - hardware.flywheel.getVelocity()) <= 80){
            if (turretInDangerZone){
                hardware.light.setPosition(0.2); //orange
            }
            else{
                hardware.light.setPosition(0.7); //purple
            }
        }
        else if (commands.intakeFull()){
            distanceSensorCounter += 1;

            if (distanceSensorCounter > 10){
                hardware.light.setPosition(0.5); //green

                if (!vibrated) {
                    gamepad1.rumble(500);
                    vibrated = true;
                }
            }
        }
        else{
            hardware.light.setPosition(0); //off
            distanceSensorCounter = 0;
            vibrated = false;
        }

        Scheduler.execute(); //update scheduler

        //update telemetry
        telemetry.addLine("Robot Data");
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", robotPose.heading());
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
        telemetry.addData("RPM Offset", commands.rpmOffset);
        telemetry.addData("Total Target RPM", commands.targetRPM + commands.rpmOffset);
        telemetry.addData("Flywheel Actual RPM", hardware.flywheel.getVelocity());
        telemetry.addData("Hood Position", hardware.hood.getPosition());
    }

    @Override
    public void stop(){
        OpModeStorage.autonomousEndPose = null;
        OpModeStorage.poseStored = false;
    }
}