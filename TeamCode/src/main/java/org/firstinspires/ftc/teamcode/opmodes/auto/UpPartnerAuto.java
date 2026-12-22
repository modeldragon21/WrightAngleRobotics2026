package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.Scheduler.execute;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.config.CompBot2026Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import dev.frozenmilk.util.collections.Cons;

@Autonomous(name = "UpPartnerAuto", group = "Autos")
public class UpPartnerAuto extends OpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;
    private final CompBot2026Config.Field field = CompBot2026Config.field;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(102.5, 135.5, 90);
    private final Pose point1 = poseFactory.of(118, 94.5, 0);
    private final Pose point2 = poseFactory.of(127, 94.5, 0);
    private final Pose point3Start = poseFactory.of(127, 94.5, 0);
    private final Pose point3 = poseFactory.of(118, 94.5, 0);
    private final Pose point4Start = poseFactory.of(118, 94.5, 0);
    private final Pose point4 = poseFactory.of(94.5, 119, 250);
    private final Pose point5 = poseFactory.of(134.5, 136, 0);
    private final Pose point5Control1 = poseFactory.of(101, 136, 0);
    private final Pose point5Segment1Start = poseFactory.of(134.5, 136, 250);
    private final Pose point5Segment1End = poseFactory.of(134.5, 136, 0);
    private final Pose point5Segment2Heading = poseFactory.of(134.5, 136, 0);
    private final Pose point6 = poseFactory.of(94.5, 119, 0);
    private final Pose point7 = poseFactory.of(131, 47, 180);
    private final Pose point7Control1 = poseFactory.of(131, 85, 0);
    private final Pose point7Segment2Start = poseFactory.of(131, 47, 280);
    private final Pose point7Segment2End = poseFactory.of(131, 47, 180);

    public String currentTarget;
    private double targetX;
    private double targetY;
    private double angleToTarget;
    private double distToTarget;
    public String alliance;
    public double turretOffset = 0;

    @Override
    public void init(){
        Scheduler.reset();

        hardware.initializeHardware(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        commands.rpmOffset = 0;
        commands.hoodOffset = 0;
        commands.turretOffset = 0;

        schedule(commands.resetBot);
        execute();
    }

    @Override
    public void start(){
        schedule(firstTip());
        resetRuntime();
    }

    @Override
    public void loop(){
        currentTarget = commands.getTarget(alliance, follower.pose().y());

        if (currentTarget != null){
            if (currentTarget.equals("Blue Lower")){
                targetX = field.blueTargetLowerX;
                targetY = field.blueTargetLowerY;
            }
            else if (currentTarget.equals("Blue Upper")){
                targetX = field.blueTargetUpperX;
                targetY = field.blueTargetUpperY;
            }
            else if (currentTarget.equals("Red Lower")){
                targetX = field.redTargetLowerX;
                targetY = field.redTargetLowerY;
            }
            else if (currentTarget.equals("Red Upper")){
                targetX = field.redTargetUpperX;
                targetY = field.redTargetUpperY;
            }
        }

        double turretPointOffset = (2 * Math.sin(follower.pose().heading())) - (2 * Math.signum(70.75 - follower.pose().y()));
        double deltaX = targetX - follower.pose().x();
        double deltaY = targetY - follower.pose().y() + turretPointOffset;
        distToTarget = Math.sqrt((deltaX * deltaX) + (deltaY * deltaY));
        angleToTarget = Math.toDegrees(Math.atan2(deltaY, deltaX));

        if (commands.flywheelOn){
            commands.aimTurret(commands.getTurretDegreeAngle(angleToTarget, Math.toDegrees(follower.pose().heading())));
            commands.setFlywheelAndHood(distToTarget);
        }

        follower.update();
        Scheduler.execute();

        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("flywheel RPM", hardware.flywheel.getVelocity());
        telemetry.addData("target", currentTarget);

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }
    }

    public Command firstTip(){
        return sequential(
                commands.startFlywheel,
                commands.startShootRoutine,
                waitMs(2000),
                commands.stopShootRoutine,
                commands.stopFlywheel,
                follow(follower, path1()),
                commands.lowerFlowerIntake,
                commands.startIntake,
                waitMs(100),
                race(follow(follower, path2()), waitMs(1000)),
                waitMs(1500),
                follow(follower, path3()),
                commands.stopIntake,
                follow(follower, path4()),
                race(waitUntil(() -> commands.checkForHiveCell() != null), waitMs(15000)),
                thirdTip()
        );
    }

    public Command thirdTip(){
        if (getRuntime() < 18){
            return sequential(
                    commands.startFlywheel,
                    commands.startShootRoutine,
                    waitMs(2000),
                    commands.stopShootRoutine,
                    commands.stopFlywheel,
                    commands.startIntake,
                    follow(follower, path5()),
                    waitMs(1000),
                    commands.stopIntake,
                    follow(follower, path6()),
                    commands.startFlywheel,
                    commands.startShootRoutine,
                    waitMs(2000),
                    commands.stopShootRoutine,
                    commands.stopFlywheel,
                    follow(follower, path7())
            );
        }
        else{
            return sequential(
                    follow(follower, path8())
            );
        }

    }

    public Path path1() {
        return Paths.line(start, point1).constant(point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).constant(point2)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5).heading(Interpolator.piecewise().until(0.4026, Interpolator.linear(point5Segment1Start, point5Segment1End)).until(1, Interpolator.constant(point5Segment2Heading)));
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }

    public Path path7() {
        return Paths.curve(point6, point7Control1, point7).heading(Interpolator.piecewise().until(0.7993, Interpolator.tangent).until(1, Interpolator.linear(point7Segment2Start, point7Segment2End)));
    }

    public Path path8(){
        return Paths.curve(point4, point7Control1, point7).heading(Interpolator.piecewise().until(0.7993, Interpolator.tangent).until(1, Interpolator.linear(point7Segment2Start, point7Segment2End)));
    }
}
