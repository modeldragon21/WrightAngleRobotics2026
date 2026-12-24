package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.Scheduler.cancel;
import static com.pedropathing.ivy.Scheduler.execute;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.OpModeStorage;
import org.firstinspires.ftc.teamcode.config.CompBot2026Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.function.BooleanSupplier;

@Autonomous(name = "SoloAuto", group = "Autos")
public class SoloAuto extends OpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;
    private final CompBot2026Config.Field field = CompBot2026Config.field;
    private final CompBot2026Config.PositionStorage positionStorage = CompBot2026Config.positionStorage;

    private Follower follower;

    public PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(38, 8, 180);
    private final Pose path1 = poseFactory.of(5, 8, 180);
    private final Pose point2 = poseFactory.of(46.5, 119, 180);
    private final Pose point2Control1 = poseFactory.of(46, 8, 0);
    private final Pose point2Control2 = poseFactory.of(8, 119, 0);
    private final Pose point3 = poseFactory.of(46.4965, 122, 90);
    private final Pose point4 = poseFactory.of(46.5, 129, 90);
    private final Pose point5 = poseFactory.of(46.5, 125, 90);
    private final Pose point6 = poseFactory.of(46.5, 129, 90);
    private final Pose point7 = poseFactory.of(46.5, 125, 90);
    private final Pose point8 = poseFactory.of(22.5, 50, 73.1014);
    private final Pose point9 = poseFactory.of(12, 51, 180);
    private final Pose point9a = poseFactory.of(16, 51, 180);
    private final Pose point10 = poseFactory.of(46.5, 119, 180);
    private final Pose point10Control1 = poseFactory.of(46.5, 47, 0);
    private final Pose point10Control2 = poseFactory.of(13.5012, 119, 0);
    private final Pose point11 = poseFactory.of(46.5, 120, 290);
    private final Pose point12Start = poseFactory.of(46.5, 120, 290);
    private final Pose point12 = poseFactory.of(10, 95, 0);
    private final Pose point12Control1 = poseFactory.of(38, 95, 0);

    public String currentTarget;
    private double targetX;
    private double targetY;
    private double angleToTarget;
    private double distToTarget;
    public String alliance = "red";
    public double turretOffset = 0;

    @Override
    public void init() {
        Scheduler.reset();

        hardware.initializeHardware(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        commands.rpmOffset = 0;
        commands.hoodOffset = 0;
        commands.turretOffset = 0;

        hardware.limelight.start();
        hardware.limelight.pipelineSwitch(0);

        schedule(commands.resetBot);
        execute();
    }

    @Override
    public void start(){
        schedule(autoRoutine());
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

        if (currentTarget != null){
            commands.aimTurret(commands.getTurretDegreeAngle(angleToTarget, Math.toDegrees(follower.pose().heading())));
            commands.setFlywheelAndHood(distToTarget);
        }

        follower.update();
        Scheduler.execute();

        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("flywheel RPM", hardware.flywheel.getVelocity());
        telemetry.addData("target RPM", commands.targetRPM + commands.rpmOffset);
        telemetry.addData("target", currentTarget);

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }
    }

    public void stop(){
        hardware.limelight.stop();
        positionStorage.autonomousEndPose = follower.pose();
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                commands.changeTurretOffset(-3),
                commands.changeHoodOffset(0),
                commands.changeRPMOffset(-10),
                commands.startFlywheel,
                waitMs(500),
                commands.startShootRoutine,
                waitMs(1500),
                commands.stopShootRoutine,
                commands.stopFlywheel,
                commands.changeRPMOffset(-10),
                commands.changeHoodOffset(0),
                commands.changeTurretOffset(3),
                commands.startIntake,
                race(follow(follower, path1()), waitMs(1500)),
                waitMs(1000),
                commands.stopIntake,
                follow(follower, path2()),
                commands.changeHoodOffset(0.028),
                commands.changeRPMOffset(-20),
                commands.changeTurretOffset(2),
                commands.startFlywheel.with(
                        commands.lowerFlowerIntake
                                .then(waitMs(200))
                                .then(follow(follower, path3()))
                                .then(commands.updateFlywheel)
                        ),
                commands.startShootRoutine,
                waitMs(2000),
                commands.stopShootRoutine,
                commands.startIntake,
                race(follow(follower, path4()), waitMs(400)),
                waitMs(400),
                follow(follower, path5()),
                waitMs(400),
                race(follow(follower, path6()), waitMs(400)),
                commands.stopIntake,
                commands.updateFlywheel,
                commands.changeRPMOffset(-10),
                commands.changeHoodOffset(-0.008),
                commands.startShootRoutine.with(follow(follower, path7())),
                waitMs(1000),
                commands.stopShootRoutine,
                commands.stopFlywheel,
                follow(follower, path8()),
                commands.startIntake,
                race(follow(follower, path9()), waitMs(500)),
                waitMs(500),
                follow(follower, path9a()),
                waitMs(500),
                race(follow(follower, path9b()), waitMs(500)),
                waitMs(1000),
                commands.stopIntake,
                follow(follower, path10()).with(waitMs(500).then(commands.raiseFlowerIntake)),
                follow(follower, path11()),
                race(lookForHive, wait)
        );
    }

    public Command wait = Command.build()
            .setStart(this::resetTimer)
            .setDone(() -> getRuntime() > 1.5)
            .setEnd(endCondition -> {
                if (!endCondition.equals(EndCondition.INTERRUPTED)){
                    schedule(park());
                }
            });

    public Command lookForHive = Command.build()
            .setDone(() -> commands.checkForHiveCell() != null)
            .setEnd(endCondition -> {
                if (!endCondition.equals(EndCondition.INTERRUPTED)){
                    schedule(runExtraShot());
                }
            });

    public Command runExtraShot(){
        return sequential(
                commands.changeHoodOffset(0.01),
                commands.startFlywheel,
                commands.startShootRoutine,
                waitMs(1500),
                commands.stopShootRoutine,
                commands.stopFlywheel,
                commands.raiseFlowerIntake,
                follow(follower, path12()),
                commands.aimTurretCommand(315)
        );
    }

    public Command park(){
        return sequential(
                commands.stopShootRoutine,
                commands.raiseFlowerIntake,
                follow(follower, path12()),
                commands.aimTurretCommand(315)
        );
    }

    public void resetTimer(){
        resetRuntime();
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(1.0),
                        Constants.foresightConfig.maxDecelerationConstraint.at(1.0)
                );
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2Control2, point2).reverseTangent()
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(1.0),
                        Constants.foresightConfig.maxDecelerationConstraint.at(ForesightConfig.Constraint.NONE)
                );
    }

    public Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(1.0)
                );
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(1.0)
                );
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(1.0)
                );
    }

    public Path path7() {
        return Paths.line(point6, point7).constant(point7)
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.3)
                );
    }

    public Path path8() {
        return Paths.line(point7, point8).reverseTangent();
    }

    public Path path9() {
        return Paths.line(point8, point9).constant(point9);
    }

    public Path path9a(){
        return Paths.line(point9, point9a).constant(point9a);
    }

    public Path path9b(){
        return Paths.line(point9a, point9).constant(point9);
    }

    public Path path10() {
        return Paths.curve(point9, point10Control1, point10Control2, point10).reverseTangent();
    }

    public Path path11() {
        return Paths.line(point10, point11).constant(point11);
    }

    public Path path12() {
        return Paths.curve(point12Start, point12Control1, point12).linear(point12Start, point12);
    }
}