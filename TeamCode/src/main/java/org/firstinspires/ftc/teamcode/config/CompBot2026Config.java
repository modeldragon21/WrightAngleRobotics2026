package org.firstinspires.ftc.teamcode.config;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;

import com.pedropathing.ivy.Command;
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

        public PIDFCoefficients teleopFlywheelPIDF = new PIDFCoefficients(10,0,0,19.2);
        public PIDFCoefficients autoFlywheelPIDF = new PIDFCoefficients(10,0,0,17.2);

        public double flowerIntakeRaisedPosition = 0.3644;
        public double flowerIntakeLoweredPosition = 1;

        public double blockerOpenPosition = 0.07;
        public double blockerClosedPosition = 0.49;

        public double hoodLowPosition = 1;
        public double hoodHighPosition = 0.65;

        public void initializeHardware(HardwareMap hardwareMap, boolean isAuto){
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

            flywheel2 = hardwareMap.get(DcMotorEx.class, flywheel2Name);
            flywheel2.setDirection(flywheel2Direction);

            if (isAuto){
                flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, autoFlywheelPIDF);
                flywheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, autoFlywheelPIDF);
            }
            else{
                flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, teleopFlywheelPIDF);
                flywheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, teleopFlywheelPIDF);
            }

            hood = hardwareMap.get(Servo.class, hoodName);

            blocker = hardwareMap.get(Servo.class, blockerName);

            flowerIntake = hardwareMap.get(Servo.class, flowerIntakeName);
        }
    }

    public static Commands commands = new Commands();

    public static class Commands {
        public boolean shootRoutineActive = false;
        public double targetRPM = 960;

        public Command startIntake = instant(() -> hardware.intake.setPower(1.0));
        public Command startLoader = instant(() -> hardware.intake.setPower(0.75));
        public Command reverseIntake = instant(() -> hardware.intake.setPower(-1.0));
        public Command stopIntakeLoader = instant(() -> hardware.intake.setPower(0.0));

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
                    .setDone(() -> Math.abs(target - hardware.flywheel.getVelocity()) <= 20);
        }

        public Command stopFlywheel = instant(() -> {
            hardware.flywheel.setVelocity(0);
            hardware.flywheel2.setVelocity(0);
            shootRoutineActive = false;
        });

        public Command setHoodPosition(double pos){
            return instant(() -> hardware.hood.setPosition(pos));
        }

        public Command startShootRoutine =
                spinFlywheelToRPM(targetRPM)
                        .then(openBlocker)
                        .then(waitMs(100))
                        .then(startLoader);

        public Command startAutoShootRoutine =
                spinFlywheelToRPM(targetRPM)
                        .then(startLoader)
                        .then(waitMs(300))
                        .then(stopIntakeLoader)
                        .then(openBlocker)
                        .then(waitMs(100))
                        //first shot
                        .then(startLoader)
                        .then(waitMs(400))
                        .then(stopIntakeLoader)
                        .then(waitMs(200))
                        //second shot
                        .then(startLoader)
                        .then(waitMs(600))
                        .then(stopIntakeLoader)
                        .then(waitMs(200))
                        //third shot
                        .then(startLoader)
                        .then(waitMs(600))
                        .then(stopIntakeLoader)
                        .then(waitMs(200))
                        //shoot until end
                        .then(startLoader);

        public Command stopShootRoutine =
                stopFlywheel.with(stopIntakeLoader).with(closeBlocker);

        public void setFlywheelAndHood(double dist){
            targetRPM = 1160; //replace with actual function
            //Scheduler.schedule(setHoodPosition(hardware.hoodLowPosition)); //replace with actual function
        }

        public Command resetBot =
                stopFlywheel
                        .with(closeBlocker)
                        .with(stopIntakeLoader)
                        .with(raiseFlowerIntake);
                        //.with(setHoodPosition(hardware.hoodLowPosition));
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