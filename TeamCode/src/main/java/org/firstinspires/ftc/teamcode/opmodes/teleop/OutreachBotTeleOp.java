package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.OutreachBotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "OutreachBotTeleOp", group = "OutreachBot")
public class OutreachBotTeleOp extends OpMode {
    private Follower follower; //declare follower

    //declare config classes
    private final OutreachBotConfig.Hardware hardware = OutreachBotConfig.hardware;
    private final OutreachBotConfig.Commands commands = OutreachBotConfig.commands;

    //declare goal pose
    private final float goalX = 15;
    private final float goalY = 0;

    @Override
    public void init(){
        //initialize follower
        follower = Constants.create(hardwareMap);

        //set starting pose
        follower.setPose(new Pose(0,0, Math.toRadians(0)));

        //initialize hardware
        hardware.initializeHardware(hardwareMap);

        //setup starting positions
        Scheduler.schedule(
                commands.closeBlocker,
                commands.raiseIntake,
                commands.stopFlywheel,
                commands.setTurretRotation(0)
        );

        telemetry.addLine("Initialized!");
    }

    @Override
    public void loop() {
        //get drive input
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );

        ManualDrive.driveOrHold(follower, powers); //send power to motors
        follower.update(); //update follower
        Pose robotPose = follower.pose(); //update current pose

        if (gamepad1.right_trigger > 0.5){
            Scheduler.schedule(commands.startIntake);
        }
        else {
            if (!Scheduler.isScheduled(commands.shootRoutine)){
                Scheduler.schedule(commands.stopIntake);
            }
        }

        if (gamepad1.xWasPressed()){
            Scheduler.schedule(commands.shootRoutine);
        }

        if (gamepad1.bWasPressed()){
            Scheduler.cancel(commands.shootRoutine);
            Scheduler.schedule(
                    commands.stopFlywheel,
                    commands.stopLoader,
                    commands.stopIntake,
                    commands.closeBlocker
            );
        }

        //calculate distance and angle to goal
        double deltaX = goalX - robotPose.x();
        double deltaY = goalY - robotPose.y();

        double goalDist = Math.sqrt((deltaX * deltaX) + (deltaY * deltaY));
        double goalAngle = Math.toDegrees(Math.atan2(deltaY, deltaX));

        //set motors to shoot at target
        commands.setHoodAndFlywheel(goalDist);
        commands.aimTurret(goalAngle, Math.toDegrees(robotPose.heading()));

        Scheduler.execute(); //update scheduler

        //update telemetry
        telemetry.addLine("Robot Data");
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addLine();
        telemetry.addLine("Tracking Data");
        telemetry.addData("Distance to goal", goalDist);
        telemetry.addData("Angle to goal", goalAngle);
        telemetry.addLine();
        telemetry.addData("Flywheel Target RPM", hardware.flywheelTargetVelocity);
        telemetry.addData("Flywheel Actual RPM", hardware.flyWheelRight.getVelocity());
        telemetry.addData("Hood Position", hardware.hood.getPosition());
        telemetry.addData("Turret Position", hardware.turret.getCurrentPosition());
    }
}