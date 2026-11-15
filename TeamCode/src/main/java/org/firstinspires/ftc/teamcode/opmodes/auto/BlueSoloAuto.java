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

import dev.frozenmilk.util.collections.Cons;

@Autonomous(name = "BlueSoloAuto", group = "BlueAutos")
public class BlueSoloAuto extends LinearOpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;
    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(88, 136, 270);
    private final Pose path1 = poseFactory.of(85, 130, 270);
    private final Pose point2Start = poseFactory.of(85, 130, 270);
    private final Pose point2 = poseFactory.of(118, 93, 0);
    private final Pose point3 = poseFactory.of(131, 93, 0);
    private final Pose point3a = poseFactory.of(129, 95,0);
    private final Pose point3b = poseFactory.of(126, 93,0);
    private final Pose point4 = poseFactory.of(110, 93, 0);
    private final Pose point5 = poseFactory.of(110, 21.5, 90);
    private final Pose point6 = poseFactory.of(84, 21.5, 90);
    private final Pose point7Start = poseFactory.of(85, 21.5, 90);
    private final Pose point7 = poseFactory.of(94, 21.5, 270);
    private final Pose point8 = poseFactory.of(94, 12, 270);
    private final Pose point8a = poseFactory.of(96, 14, 270);
    private final Pose point8b = poseFactory.of(92, 12, 270);
    private final Pose point9 = poseFactory.of(93, 21.5, 270);
    private final Pose point10Start = poseFactory.of(93, 21.5, 270);
    private final Pose point10 = poseFactory.of(84, 21.5, 90);
    private final Pose point11Start = poseFactory.of(84, 21.5, 90);
    private final Pose point11 = poseFactory.of(130, 47, 180);
    private final Pose point11Control1 = poseFactory.of(94.5, 40, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                race(commands.startShootRoutine, waitMs(4500)),
                commands.stopShootRoutine,
                follow(follower, path2()),
                commands.lowerFlowerIntake,
                commands.startIntake,
                waitMs(300),
                race(follow(follower, path3()), waitMs(700)),
                follow(follower, path3a()),
                race(follow(follower, path3b()), waitMs(300)),
                follow(follower, path3a()),
                race(follow(follower, path3b()), waitMs(300)),
                race(follow(follower, path3c()), waitMs(300)),
                race(follow(follower, path3d()), waitMs(300)),
                waitMs(200),
                follow(follower, path4()),
                commands.stopIntakeLoader,
                follow(follower, path5()),
                follow(follower, path6()),
                commands.switchPIDF(),
                commands.setTargetRPM(980),
                commands.setHoodPosition(1),
                race(commands.startShootRoutine, waitMs(4000)),
                commands.stopShootRoutine,
                follow(follower, path7()),
                commands.startIntake,
                waitMs(300),
                race(follow(follower, path8()), waitMs(700)),
                follow(follower, path8a()),
                race(follow(follower, path8b()), waitMs(300)),
                follow(follower, path8a()),
                race(follow(follower, path8b()), waitMs(300)),
                race(follow(follower, path8c()), waitMs(300)),
                race(follow(follower, path8d()), waitMs(300)),
                waitMs(200),
                follow(follower, path9()),
                commands.stopIntakeLoader,
                commands.raiseFlowerIntake,
                follow(follower, path10()),
                commands.setTargetRPM(1000),
                race(commands.startShootRoutine, waitMs(4000)),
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

        schedule(commands.setHoodPosition(0.93));
        execute();

        commands.targetRPM = 1020;

        waitForStart();
        schedule(autoRoutine());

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

        //saves position at end of auto to be used in teleop
        OpModeStorage.autonomousEndPose = follower.pose();
        OpModeStorage.poseStored = true;
    }

    public Path path1() {
        return Paths.line(start, path1).constant(path1)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.75)
                );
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
        return Paths.line(point3, point3a).constant(point3a)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path3b(){
        return Paths.line(point3a, point3).constant(point3)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path3c(){
        return Paths.line(point3, point3b).constant(point3b)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path3d(){
        return Paths.line(point3b, point3).constant(point3)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.75)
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
                        Constants.foresightConfig.brakeAggression.at(0.07)
                );
    }

    public Path path8() {
        return Paths.line(point7, point8).constant(point8)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25)
                );
    }

    public Path path8a(){
        return Paths.line(point8, point8a).constant(point8a)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path8b(){
        return Paths.line(point8a, point8).constant(point8)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path8c(){
        return Paths.line(point8, point8b).constant(point8b)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path8d(){
        return Paths.line(point8b, point8).constant(point8)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path9() {
        return Paths.line(point8, point9).constant(point9)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.75)
                );
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.25),
                        Constants.foresightConfig.brakeAggression.at(0.07)
                );
    }

    public Path path11() {
        return Paths.curve(point11Start, point11Control1, point11).linear(point11Start, point11);
    }
}