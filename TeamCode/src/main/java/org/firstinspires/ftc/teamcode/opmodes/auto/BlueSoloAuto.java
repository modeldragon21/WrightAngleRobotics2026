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
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.config.CompBot2026Config;
import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "BlueSoloAuto", group = "BlueAutos")
public class BlueSoloAuto extends LinearOpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(88, 136, 270);
    private final Pose path1 = poseFactory.of(88, 130, 270);
    private final Pose point2Start = poseFactory.of(88, 130, 270);
    private final Pose point2 = poseFactory.of(118, 94, 0);
    private final Pose point3 = poseFactory.of(128, 94, 0);
    private final Pose point3a = poseFactory.of(127.55, 92, 0);
    private final Pose point4 = poseFactory.of(112, 94, 0);
    private final Pose point5 = poseFactory.of(112, 21.5, 90);
    private final Pose point6 = poseFactory.of(88, 21.5, 90);
    private final Pose point7Start = poseFactory.of(88, 21.5, 90);
    private final Pose point7 = poseFactory.of(92.5, 21.5, 270);
    private final Pose point8 = poseFactory.of(92.5, 14, 270);
    private final Pose point9 = poseFactory.of(92.5, 21.5, 270);
    private final Pose point10Start = poseFactory.of(92.5, 21.5, 270);
    private final Pose point10 = poseFactory.of(87, 21.5, 90);
    private final Pose point11Start = poseFactory.of(87, 21.5, 90);
    private final Pose point11 = poseFactory.of(130, 47, 180);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                commands.startAutoShootRoutine,
                waitMs(600),
                commands.stopShootRoutine,
                follow(follower, path2()),
                commands.lowerFlowerIntake,
                commands.startIntake,
                waitMs(300),
                race(follow(follower, path3()), waitMs(500)),
                waitMs(750),
                follow(follower, path3a()),
                follow(follower, path3b()),
                waitMs(750),
                follow(follower, path4()),
                commands.stopIntakeLoader,
                commands.raiseFlowerIntake,
                follow(follower, path5()),
                follow(follower, path6()),
                commands.startAutoShootRoutine,
                waitMs(600),
                commands.stopShootRoutine,
                follow(follower, path7()),
                commands.lowerFlowerIntake,
                commands.startIntake,
                waitMs(200),
                race(follow(follower, path8()), waitMs(500)),
                waitMs(1500),
                follow(follower, path9()),
                commands.stopIntakeLoader,
                commands.raiseFlowerIntake,
                follow(follower, path10()),
                commands.startAutoShootRoutine,
                waitMs(600),
                commands.stopShootRoutine,
                follow(follower, path11())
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

        commands.targetRPM = 1060;

        waitForStart();
        schedule(autoRoutine());

        try {
            while (opModeIsActive()) {
                follower.update();
                Scheduler.execute();

                telemetry.addData("x", follower.pose().x());
                telemetry.addData("y", follower.pose().y());
                telemetry.addData("heading", follower.pose().heading());
                telemetry.addData("flywheel RPM", hardware.flywheel.getVelocity());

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
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25)
                );
    }

    public Path path3a(){
        return Paths.line(point3, point3a).constant(point3)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path3b(){
        return Paths.line(point3a, point3).constant(point3a)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4)
                .with(
                    Constants.foresightConfig.maxPathSpeed.at(0.25)
                );
    }

    public Path path5() {
        return Paths.line(point4, point5).reverseTangent();
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25),
                        Constants.foresightConfig.brakeAggression.at(0.1)
                );
    }

    public Path path8() {
        return Paths.line(point7, point8).constant(point8)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25)
                );
    }

    public Path path9() {
        return Paths.line(point8, point9).constant(point9)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25)
                );
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25),
                        Constants.foresightConfig.maxBrakingPower.at(0.1)
                );
    }

    public Path path11() {
        return Paths.line(point11Start, point11).linear(point11Start, point11)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.75)
                );
    }
}