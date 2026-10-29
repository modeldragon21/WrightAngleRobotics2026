package org.firstinspires.ftc.teamcode.config;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

public final class CompBot2026Config {
    private CompBot2026Config(){

    }

    public static Hardware hardware = new Hardware();

    public static class Hardware {
        public DcMotor frontLeft;
        public DcMotor frontRight;
        public DcMotor backLeft;
        public DcMotor backRight;
        public DcMotor intake;
        public DcMotorEx flywheel;
        public DcMotorEx flywheel2;
        public Servo hood;
        public Servo blocker;
        public Servo flowerIntake;

        public String frontLeftName = "frontLeft";
        public String frontRightName = "frontRight";
        public String backLeftName = "backLeft";
        public String backRightName = "backRight";
        public String intakeName = "intake";
        public String flywheelName = "flywheel";
        public String flywheel2Name = "flywheel2";
        public String hoodName = "hood";
        public String blockerName = "blocker";
        public String flowerIntakeName = "flowerIntake";

        public DcMotor.Direction frontLeftDirection = DcMotor.Direction.REVERSE;
        public DcMotor.Direction frontRightDirection = DcMotor.Direction.FORWARD;
        public DcMotor.Direction backLeftDirection = DcMotor.Direction.FORWARD;
        public DcMotor.Direction backRightDirection = DcMotor.Direction.FORWARD;
        public DcMotor.Direction intakeDirection = DcMotor.Direction.FORWARD;
        public DcMotorEx.Direction flywheelDirection = DcMotorEx.Direction.REVERSE;
        public DcMotorEx.Direction flywheel2Direction = DcMotorEx.Direction.REVERSE;

        public PIDFCoefficients flywheelPIDFCoefficients = new PIDFCoefficients(5,0,0,19.2);

        public double flowerIntakeRaisedPosition = 0.3644;
        public double flowerIntakeLoweredPosition = 1;

        public double blockerOpenPosition = 0.07;
        public double blockerClosedPosition = 0.49;

        public double hoodLowPosition = 1;
        public double hoodHighPosition = 0.65;

        public void initializeHardware(HardwareMap hardwareMap){
            frontLeft = hardwareMap.get(DcMotor.class, frontLeftName);
            frontLeft.setDirection(frontLeftDirection);

            frontRight = hardwareMap.get(DcMotor.class, frontRightName);
            frontRight.setDirection(frontRightDirection);

            backLeft = hardwareMap.get(DcMotor.class, backLeftName);
            backLeft.setDirection(backLeftDirection);

            backRight = hardwareMap.get(DcMotor.class, backRightName);
            backRight.setDirection(backRightDirection);

            intake = hardwareMap.get(DcMotor.class, intakeName);
            intake.setDirection(intakeDirection);

            flywheel = hardwareMap.get(DcMotorEx.class, flywheelName);
            flywheel.setDirection(flywheelDirection);
            flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDFCoefficients);

            flywheel2 = hardwareMap.get(DcMotorEx.class, flywheel2Name);
            flywheel2.setDirection(flywheel2Direction);
            flywheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDFCoefficients);

            hood = hardwareMap.get(Servo.class, hoodName);

            blocker = hardwareMap.get(Servo.class, blockerName);

            flowerIntake = hardwareMap.get(Servo.class, flowerIntakeName);
        }
    }

    public static Commands commands = new Commands();

    public static class Commands {
        public boolean shootRoutineActive = false;
        public double targetRPM = 1060;

        public Command startIntake = instant(() -> hardware.intake.setPower(1.0));
        public Command reverseIntake = instant(() -> hardware.intake.setPower(-1.0));
        public Command stopIntake = instant(() -> hardware.intake.setPower(0.0));

        public Command openBlocker = instant(() -> hardware.blocker.setPosition(hardware.blockerOpenPosition));
        public Command closeBlocker = instant(() -> hardware.blocker.setPosition(hardware.blockerClosedPosition));

        public Command raiseFlowerIntake = instant(() -> hardware.flowerIntake.setPosition(hardware.flowerIntakeRaisedPosition));
        public Command lowerFlowerIntake = instant(() -> hardware.flowerIntake.setPosition(hardware.flowerIntakeLoweredPosition));

        public Command spinFlywheelToRPM(double target){
            return Command.build()
                    .setStart(() -> {
                        hardware.flywheel.setVelocity(target);
                        hardware.flywheel2.setVelocity(target);
                        shootRoutineActive = true;
                    })
                    .setExecute(() -> {
                        hardware.flywheel.setVelocity(target);
                        hardware.flywheel2.setVelocity(target);
                    })
                    .setDone(() -> Math.abs(target - hardware.flywheel.getVelocity()) <= 40);
        }
        public Command stopFlywheel = instant(() -> {
            hardware.flywheel.setVelocity(0);
            hardware.flywheel2.setVelocity(0);
            shootRoutineActive = false;
        });

        public Command setHoodPosition(double pos){
            return instant(() -> hardware.hood.setPosition(pos));
        }

        public Command shootRoutine =
                spinFlywheelToRPM(targetRPM)
                        .then(openBlocker)
                        .then(waitMs(300))
                        .then(startIntake)
                        .then(waitMs(2000)
                                .then(stopFlywheel, stopIntake, closeBlocker));

        public void setFlywheelAndHood(double dist){
            targetRPM = 1060; //replace with actual function
            Scheduler.schedule(setHoodPosition(hardware.hoodLowPosition)); //replace with actual function
        }

        public Command resetBot =
                stopFlywheel
                        .with(closeBlocker)
                        .with(stopIntake)
                        .with(raiseFlowerIntake)
                        .with(setHoodPosition(hardware.hoodLowPosition));
    }

    public static Field field = new Field();

    public static class Field {
        public double blueTargetUpperX = 84.05;
        public double blueTargetUpperY = 81.00;

        public double blueTargetLowerX = 84.05;
        public double blueTargetLowerY = 60.50;

        public double redTargetUpperX = 58.02;
        public double redTargetUpperY = 81.00;

        public double redTargetLowerX = 58.02;
        public double redTargetLowerY = 60.50;
    }
}