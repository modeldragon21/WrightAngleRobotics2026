package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.execute;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.config.CompBot2026Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Disabled
@Autonomous(name = "AutoTest", group = "Tests")
public class AutoTest extends LinearOpMode{
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(88.3294, 133.8922, 270);
    private final Pose path1 = poseFactory.of(118.5, 94.5, 270);
    private final Pose point2 = poseFactory.of(118.5, 47, 270);
    private final Pose point3 = poseFactory.of(71, 22.5, 179.6652);
    private final Pose point3Control1 = poseFactory.of(118.7876, 22.2208, 0);
    private final Pose point4Start = poseFactory.of(71, 22.5, 180);
    private final Pose point4 = poseFactory.of(22.5, 35, 90);
    private final Pose point5 = poseFactory.of(22, 118.5, 90);
    private final Pose point6 = poseFactory.of(70.75, 70.75, -90);
    private final Pose point6Control1 = poseFactory.of(70.5464, 118.6307, 0);
    private final Pose point6Segment1Start = poseFactory.of(70.75, 70.75, 0);
    private final Pose point6Segment1End = poseFactory.of(70.75, 70.75, 45);
    private final Pose point6Segment2Start = poseFactory.of(70.75, 70.75, 45);
    private final Pose point6Segment2End = poseFactory.of(70.75, 70.75, 270);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                commands.lowerFlowerIntake,
                waitMs(500),
                commands.raiseFlowerIntake,
                commands.startIntake,
                follow(follower, path2()),
                commands.stopIntakeLoader,
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        hardware.initializeHardware(hardwareMap, false);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        schedule(commands.resetBot);
        execute();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).tangent();
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }

    public Path path6() {
        return Paths.curve(point5, point6Control1, point6).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(point6Segment1Start, point6Segment1End)).until(1, Interpolator.linear(point6Segment2Start, point6Segment2End)));
    }
}
