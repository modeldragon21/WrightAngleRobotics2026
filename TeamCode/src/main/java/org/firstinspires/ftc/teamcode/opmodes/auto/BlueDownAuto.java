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
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.config.CompBot2026Config;
import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Disabled
@Autonomous(name = "BlueDownAuto", group = "BlueAutos")
public class BlueDownAuto extends LinearOpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(85.5, 6, 90);
    private final Pose path1 = poseFactory.of(85.5, 22.75, 90);
    private final Pose point2Start = poseFactory.of(85.5, 22.75, 90);
    private final Pose point2 = poseFactory.of(94.75, 22.75, 270);
    private final Pose point3 = poseFactory.of(94.75, 14, 270);
    private final Pose point4 = poseFactory.of(94.75, 22.75, 270);
    private final Pose point5Start = poseFactory.of(94.75, 22.75, 270);
    private final Pose point5 = poseFactory.of(85.5, 22.75, 90);
    private final Pose point6 = poseFactory.of(130, 22.75, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                waitMs(10000),
                commands.startShootRoutine,
                waitMs(3000),
                commands.stopShootRoutine,
                follow(follower, path2()),
                commands.lowerFlowerIntake,
                commands.startIntake,
                waitMs(200),
                race(follow(follower, path3()), waitMs(500)),
                follow(follower, path4()),
                commands.stopIntakeLoader,
                commands.raiseFlowerIntake,
                follow(follower, path5()),
                commands.startShootRoutine,
                follow(follower, path6())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        hardware.initializeHardware(hardwareMap, true);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        schedule(commands.resetBot);
        execute();

        waitForStart();
        schedule(autoRoutine());

        try {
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
        finally {
            //saves position at end of auto to be used in teleop
            OpModeStorage.autonomousEndPose = follower.pose();
            OpModeStorage.poseStored = true;
        }
    }

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25),
                        Constants.foresightConfig.maxBrakingPower.at(0.1)
                );
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25)
                );
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25)
                );
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25),
                        Constants.foresightConfig.maxBrakingPower.at(0.1)
                );
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }
}