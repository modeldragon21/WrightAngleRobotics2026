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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.config.CompBot2026Config;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "DownPartnerAuto", group = "Autos")
public class DownPartnerAuto extends OpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;
    private final CompBot2026Config.Field field = CompBot2026Config.field;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(85.5, 7.5, 90);
    private final Pose path1 = poseFactory.of(85.5, 22.75, 90);
    private final Pose point2Start = poseFactory.of(85.5, 22.75, 90);
    private final Pose point2 = poseFactory.of(94, 22.75, 110);
    private final Pose point3 = poseFactory.of(94, 16, 270);
    private final Pose point4 = poseFactory.of(94, 22.75, -90);
    private final Pose point5Start = poseFactory.of(94, 22.75, 270);
    private final Pose point5 = poseFactory.of(130, 24, 180);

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

        hardware.limelight.start();
        hardware.limelight.pipelineSwitch(0);

        schedule(commands.resetBot);
        execute();
    }

    @Override
    public void start(){
        schedule(moveAndWait());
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

        if (currentTarget != null && follower.pathIndex() > 0){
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

    public Command moveAndWait(){
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                waitMs(200),
                race(waitUntil(() -> commands.checkForHiveCell() != null), waitMs(20000)),
                finishAuto()
        );
    }

    public Command finishAuto(){
        if (getRuntime() < 20){
            return sequential(
                    waitMs(500),
                    commands.changeHoodOffset(0.02),
                    commands.startFlywheel,
                    commands.startShootRoutine,
                    waitMs(2000),
                    commands.stopShootRoutine,
                    commands.stopFlywheel,
                    commands.lowerFlowerIntake,
                    commands.startIntake,
                    race(follow(follower, path3()), waitMs(1000)),
                    waitMs(1500),
                    follow(follower, path4()),
                    commands.stopIntake,
                    commands.startFlywheel,
                    commands.startShootRoutine,
                    waitMs(1500),
                    commands.stopShootRoutine,
                    commands.stopFlywheel,
                    follow(follower, path5()),
                    commands.raiseFlowerIntake
            );
        }
        else{
            return sequential(
                    follow(follower, path6())
            );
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
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent()
                .with(
                        Constants.foresightConfig.maxPathSpeed.at(0.5)
                );
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point2, point5).linear(point2, point5);
    }
}
