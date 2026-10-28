package org.firstinspires.ftc.teamcode.config;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

public final class OutreachBotConfig {
    private OutreachBotConfig(){

    }

    public static Hardware hardware = new Hardware();

    public static class Hardware {
        public DcMotor intake = null;
        public DcMotorEx flyWheelLeft = null;
        public DcMotorEx flyWheelRight = null;
        public DcMotor turret = null;
        public Servo hood = null;
        public Servo intakeServo = null;
        public Servo blocker = null;
        public CRServo loader = null;
        public double flywheelTargetVelocity = 850;
        public int turretTargetPosition = 0;

        public void initializeHardware(HardwareMap hardwareMap) {
            intake = hardwareMap.get(DcMotor.class, "intake");
            flyWheelLeft = hardwareMap.get(DcMotorEx.class, "flywheelLeft");
            flyWheelRight = hardwareMap.get(DcMotorEx.class, "flywheelRight");
            turret = hardwareMap.get(DcMotor.class, "turret");

            intake.setDirection(DcMotorSimple.Direction.REVERSE);
            flyWheelLeft.setDirection(DcMotorSimple.Direction.REVERSE);
            flyWheelRight.setDirection(DcMotorSimple.Direction.FORWARD);
            turret.setDirection(DcMotorSimple.Direction.FORWARD);

            PIDFCoefficients pidfCoefficients = new PIDFCoefficients(100, 0.0, 0.0, 14.3);
            flyWheelRight.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setTargetPosition(0);
            turret.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            hood = hardwareMap.get(Servo.class, "hood");
            intakeServo = hardwareMap.get(Servo.class, "intakeServo");
            blocker = hardwareMap.get(Servo.class, "blocker");
            loader = hardwareMap.get(CRServo.class, "loader");

            loader.setDirection(CRServo.Direction.REVERSE);
        }
    }

    public static Commands commands = new Commands();

    public static class Commands {
        public void setHoodAndFlywheel(double dist){
            if (dist <= 112){
                Scheduler.schedule(setFlywheelTargetVelocity((0.079 * (dist * dist)) + (1.44 * dist) + 600)); // + 579
            }
            else if (dist > 112){
                Scheduler.schedule(setFlywheelTargetVelocity((5.75 * dist) + 1093));
            }

            double hoodPos = (0.00391 * dist) + 0.626;
            if (hoodPos > 1){
                hoodPos = 1;
            }
            Scheduler.schedule(setHood(hoodPos));
        }

        public void aimTurret(double goalAngle, double robotHeading){
            double headingAngle = robotHeading;

            if (headingAngle > 180){
                headingAngle = -Math.abs(360 - headingAngle);
            }

            double degreeAngle = goalAngle - headingAngle;

            if (degreeAngle > 360){
                degreeAngle -= 360;
            }

            double motorAngle = degreeAngle * (1200.0 / 360.0);

            Scheduler.schedule(setTurretRotation((int) motorAngle));

            hardware.turret.setPower(1.0);
            hardware.turret.setTargetPosition(hardware.turretTargetPosition);
        }

        public Command startFlywheel = Command.build()
                .setStart(() -> {
                    hardware.flyWheelRight.setVelocity(hardware.flywheelTargetVelocity);
                    hardware.flyWheelLeft.setVelocity(hardware.flywheelTargetVelocity);
                })
                .setExecute(() -> {
                    hardware.flyWheelRight.setVelocity(hardware.flywheelTargetVelocity);
                    hardware.flyWheelLeft.setVelocity(hardware.flywheelTargetVelocity);
                })
                .setDone(() -> Math.abs(hardware.flywheelTargetVelocity - hardware.flyWheelRight.getVelocity()) < 30);

        public Command stopFlywheel = instant(() -> {
            hardware.flyWheelRight.setVelocity(0);
            hardware.flyWheelLeft.setVelocity(0);
        });

        public Command setFlywheelTargetVelocity(double vel){
            return instant(() -> hardware.flywheelTargetVelocity = vel);
        }

        public Command startIntake = instant(() -> hardware.intake.setPower(1.0));
        public Command stopIntake = instant(() -> hardware.intake.setPower(0));

        public Command startLoader = instant(() -> hardware.loader.setPower(1.0));
        public Command stopLoader = instant(() -> hardware.loader.setPower(0));

        public Command openBlocker = instant(() -> hardware.blocker.setPosition(0.9));
        public Command closeBlocker = instant(() -> hardware.blocker.setPosition(0.3));

        public Command raiseIntake = instant(() -> hardware.intakeServo.setPosition(0.6));

        public Command setHood(double pos){
            return Command.build()
                    .setStart(() -> hardware.hood.setPosition(pos))
                    .setDone(() -> hardware.hood.getPosition() == pos);
        }

        public Command setTurretRotation(int pos){
            return instant(() -> hardware.turretTargetPosition = pos);
        }

        public Command shootRoutine =
                startFlywheel
                        .then(openBlocker)
                        .then(startLoader, startIntake)
                        .then(waitMs(3000)
                                .then(stopLoader, stopIntake, stopFlywheel, closeBlocker));
    }
}