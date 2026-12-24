package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.config.CompBot2026Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

@TeleOp(name = "MainTeleOp", group = "TeleOp")
public class MainTeleOp extends OpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;
    private final CompBot2026Config.Field field = CompBot2026Config.field;
    private final CompBot2026Config.PositionStorage positionStorage = CompBot2026Config.positionStorage;

    private Follower follower;
    public Pose defaultStartPose = new Pose(10, 95, Math.toRadians(0));
    public double headingOffset = 0;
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
    private int distanceSensorCounter = 0;
    private boolean vibrated = false;
    private boolean flowerIntakeRaised = true;
    private boolean turretInDangerZone = false;
    private enum IntakeMode {INTAKE, REVERSE, STOPPED, SHOOTING}
    private IntakeMode lastIntakeMode = null;

    //loop time optimization variables
    private List<LynxModule> hubs;
    private long lastIntakeCommandNanos = 0;
    private double flywheelVelocity = 0;
    private long lastFlywheelReadNanos = 0;
    private long lastRumbleNanos = 0;
    private long lastTelemetryNanos = 0;
    private int loopsSinceTelemetry = 0;

    //loop time settings
    private static final double TELEMETRY_PERIOD_MS = 100;
    private static final double FLYWHEEL_READ_PERIOD_MS = 50; //for the light and telemetry only
    private static final double RUMBLE_PERIOD_MS = 50; //must be shorter than the 100 ms rumble so it feels continuous
    private static final int INTAKE_FULL_READINGS = 6; //one reading every 75 ms, so about 0.4 seconds

    @Override
    public void init(){
        Scheduler.reset();

        hardware.initializeHardware(hardwareMap);
        hardware.limelight.stop();

        follower = Constants.create(hardwareMap);

        if (positionStorage.autonomousEndPose != null){
            follower.setPose(positionStorage.autonomousEndPose);
        }
        else{
            follower.setPose(defaultStartPose);
        }

        follower.update();

        //one bulk read per hub per loop, the cache is cleared at the top of loop()
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs){
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        commands.targetRPM = 1700;
        commands.rpmOffset = 0;
        commands.hoodOffset = 0;
        commands.turretOffset = 0;

        telemetry.addLine("Initialized!");
    }

    @Override
    public void start(){
        Scheduler.schedule(commands.resetBot);
        Scheduler.execute();

        lastTelemetryNanos = System.nanoTime();
    }

    @Override
    public void loop(){
        long now = System.nanoTime();
        loopsSinceTelemetry += 1;

        //clear caches on both control hubs
        for (LynxModule hub : hubs){
            hub.clearBulkCache();
        }

        //get drive input
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * speedMulti,
                -gamepad1.left_stick_x * speedMulti,
                -gamepad1.right_stick_x * speedMulti,
                follower.pose().heading() + Math.toRadians(headingOffset)
        );

        //send power to motors, threshold is scaled so slow mode has the same stick dead zone as full speed
        ManualDrive.driveOrHold(follower, powers, 0.1 * speedMulti, 0.2);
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
            if (gamepad1.dpad_up){
                if (alliance.equals("blue")){
                    relocalizeAtPose(field.blueRelocalizePointUp);
                }
                else{
                    relocalizeAtPose(field.redRelocalizePointUp);
                }
            }
            if (gamepad1.dpad_left){
                if (alliance.equals("blue")){
                    relocalizeAtPose(field.blueRelocalizePointLeft);
                }
                else{
                    relocalizeAtPose(field.redRelocalizePointLeft);
                }
            }
            if (gamepad1.dpad_down){
                if (alliance.equals("blue")){
                    relocalizeAtPose(field.blueRelocalizePointDown);
                }
                else{
                    relocalizeAtPose(field.redRelocalizePointDown);
                }
            }
            if (gamepad1.dpad_right){
                if (alliance.equals("blue")){
                    relocalizeAtPose(field.blueRelocalizePointRight);
                }
                else{
                    relocalizeAtPose(field.redRelocalizePointRight);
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
                relocalizeAtPose(new Pose (follower.pose().x(), follower.pose().y(), Math.toRadians(0)));
            }
            else{
                relocalizeAtPose(new Pose (follower.pose().x(), follower.pose().y(), Math.toRadians(180)));
            }
        }

        //update intake state based on control
        IntakeMode intakeMode;
        if (gamepad2.a){
            intakeMode = IntakeMode.INTAKE;
        }
        else if (gamepad2.y){
            intakeMode = IntakeMode.REVERSE;
        }
        else if (!commands.shootRoutineActive || gamepad2.right_trigger == 0){
            intakeMode = IntakeMode.STOPPED;
        }
        else{
            intakeMode = IntakeMode.SHOOTING;
        }

        //send new commands to the intake when it is changed or after a certain amount of time
        if (intakeMode != lastIntakeMode || periodElapsed(now, lastIntakeCommandNanos, hardware.writeRefreshMs)){
            switch (intakeMode){
                case INTAKE:
                    Scheduler.schedule(commands.startIntake);
                    Scheduler.schedule(commands.stopLoader);
                    Scheduler.schedule(commands.closeBlocker);
                    break;
                case REVERSE:
                    Scheduler.schedule(commands.reverseIntake);
                    Scheduler.schedule(commands.reverseLoader);
                    Scheduler.schedule(commands.openBlocker);
                    break;
                case STOPPED:
                    Scheduler.schedule(commands.stopIntake);
                    Scheduler.schedule(commands.stopLoader);
                    Scheduler.schedule(commands.closeBlocker);
                    break;
                case SHOOTING:
                    break;
            }
            lastIntakeMode = intakeMode;
            lastIntakeCommandNanos = now;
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
            deltaX = (targetX - (0.6 * xVel)) - robotPose.x();
            deltaY = (targetY - (0.6 * yVel)) - robotPose.y() + turretPointOffset;
            distToTarget = Math.sqrt(Math.pow(deltaX, 2) + Math.pow(deltaY, 2));
            angleToTarget = Math.toDegrees(Math.atan2(deltaY, deltaX));

            //start shoot routine if right trigger was pressed
            if (gamepad2.rightTriggerWasPressed()){
                Scheduler.schedule(commands.startShootRoutine);
                lastIntakeMode = null; //the shoot routine changed the intake, so send the intake commands again next loop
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

            if (periodElapsed(now, lastRumbleNanos, RUMBLE_PERIOD_MS)){
                gamepad2.rumble(100);
                lastRumbleNanos = now;
            }
        }

        //the light and telemetry don't need a new flywheel reading every loop
        if (periodElapsed(now, lastFlywheelReadNanos, FLYWHEEL_READ_PERIOD_MS)){
            flywheelVelocity = hardware.flywheel.getVelocity();
            lastFlywheelReadNanos = now;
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
            //intakeFull() reuses readings between sensor updates, so only count new ones
            if (commands.intakeReadingIsNew){
                distanceSensorCounter += 1;
            }

            if (distanceSensorCounter >= INTAKE_FULL_READINGS){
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

        //update telemetry (if needed)
        if (periodElapsed(now, lastTelemetryNanos, TELEMETRY_PERIOD_MS)){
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
            telemetry.addLine();
            telemetry.addData("Loop Time", (now - lastTelemetryNanos) / 1e6 / loopsSinceTelemetry);

            lastTelemetryNanos = now;
            loopsSinceTelemetry = 0;
        }
    }

    @Override
    public void stop(){
        OpModeStorage.autonomousEndPose = null;
        OpModeStorage.poseStored = false;
    }

    private void relocalizeAtPose(Pose pose){
        follower.setPose(pose);

        if (follower.holding()){
            follower.hold(follower.pose());
        }
    }

    private static boolean periodElapsed(long now, long last, double periodMs){
        return now - last >= periodMs * 1e6;
    }
}