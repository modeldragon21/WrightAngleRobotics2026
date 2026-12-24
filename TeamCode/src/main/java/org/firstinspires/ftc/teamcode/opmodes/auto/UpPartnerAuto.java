package org.firstinspires.ftc.teamcode.opmodes.auto;

import static com.pedropathing.ivy.Scheduler.execute;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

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

import org.firstinspires.ftc.teamcode.config.CompBot2026Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "UpPartnerAuto", group = "Autos")
public class UpPartnerAuto extends OpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;
    private final CompBot2026Config.Field field = CompBot2026Config.field;
    private final CompBot2026Config.PositionStorage positionStorage = CompBot2026Config.positionStorage;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(102.5, 135.5, 0);
    private final Pose path1 = poseFactory.of(135, 135.5, 0);
    private final Pose point2 = poseFactory.of(106, 119, -115);
    private final Pose point2Segment1Heading = poseFactory.of(106, 119, 0);
    private final Pose point2Segment2Start = poseFactory.of(106, 119, 0);
    private final Pose point2Segment2End = poseFactory.of(106, 119, 245);
    private final Pose point3Start = poseFactory.of(106, 119, 245);
    private final Pose point3 = poseFactory.of(129, 95, 0);
    private final Pose point3Control1 = poseFactory.of(106, 95, 0);
    private final Pose point3a = poseFactory.of(124, 95, 0);
    private final Pose point4Start = poseFactory.of(129, 95, 0);
    private final Pose point4 = poseFactory.of(106, 119, 285);
    private final Pose point5 = poseFactory.of(130, 48, -180);
    private final Pose point5Segment2Start = poseFactory.of(130, 48, -71.3233);
    private final Pose point5Segment2End = poseFactory.of(130, 48, 180);

    public String currentTarget;
    private double targetX;
    private double targetY;
    private double angleToTarget;
    private double distToTarget;
    public String alliance = "blue";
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
        hardware.limelight.start();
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

    public void stop(){
        hardware.limelight.stop();
        positionStorage.autonomousEndPose = follower.pose();
    }

    public Command firstTip(){
        return sequential(
                commands.changeTurretOffset(-2),
                commands.startFlywheel,
                waitMs(500),
                commands.startShootRoutine,
                waitMs(1500),
                commands.stopShootRoutine,
                commands.stopFlywheel,
                commands.changeTurretOffset(2),
                commands.startIntake,
                race(follow(follower, path1()), waitMs(1500)),
                waitMs(1000),
                commands.stopIntake,
                follow(follower, path2()),
                waitMs(1000),
                race(lookForHive, wait)
        );
    }

    public Command wait = Command.build()
            .setDone(() -> getRuntime() > 20)
            .setEnd(endCondition -> {
               if (!endCondition.equals(EndCondition.INTERRUPTED)){
                   schedule(park());
               }
            });

    public Command lookForHive = Command.build()
            .setDone(() -> commands.checkForHiveCell() != null)
            .setEnd(endCondition -> {
                if (!endCondition.equals(EndCondition.INTERRUPTED)){
                    schedule(thirdTip());
                }
            });

    public Command thirdTip(){
        return sequential(
                commands.startFlywheel,
                waitMs(700),
                commands.startShootRoutine,
                waitMs(1500),
                commands.stopShootRoutine,
                commands.stopFlywheel,
                commands.lowerFlowerIntake,
                commands.startIntake,
                race(follow(follower, path3()), waitMs(1000)),
                waitMs(500),
                follow(follower, path3a()),
                waitMs(500),
                race(follow(follower, path3b()), waitMs(500)),
                waitMs(500),
                follow(follower, path4()),
                commands.changeHoodOffset(0.01),
                commands.startFlywheel,
                commands.startShootRoutine,
                waitMs(1500),
                commands.stopShootRoutine,
                commands.stopFlywheel,
                commands.raiseFlowerIntake,
                follow(follower, path5())
        );
    }

    public Command park(){
        return sequential(
                follow(follower, abort())
        );
    }

    public Path path1() {
        return Paths.line(start, path1).constant(path1)
                .with(
                        Constants.foresightConfig.maxDecelerationConstraint.at(0.5)
                );
    }

    public Path path2() {
        return Paths.line(path1, point2).heading(Interpolator.piecewise().until(0.4039, Interpolator.constant(point2Segment1Heading)).until(1, Interpolator.linear(point2Segment2Start, point2Segment2End)));
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path3a(){
        return Paths.line(point3, point3a).constant(point3a);
    }

    public Path path3b(){
        return Paths.line(point3a, point3).constant(point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).heading(Interpolator.piecewise().until(0.7025, Interpolator.tangent).until(1, Interpolator.linear(point5Segment2Start, point5Segment2End)));
    }

    public Path abort(){
        return Paths.line(point2, point5).heading(Interpolator.piecewise().until(0.7025, Interpolator.tangent).until(1, Interpolator.linear(point5Segment2Start, point5Segment2End)));
    }
}
