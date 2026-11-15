package org.firstinspires.ftc.teamcode.config;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;

import com.pedropathing.ivy.Command;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.ArrayList;
import java.util.List;

public final class CompBot2026Config {
    private CompBot2026Config(){

    }

    public static Hardware hardware = new Hardware();

    public static class Hardware {
        public DcMotor frontLeft;
        public DcMotor frontRight;
        public DcMotor backLeft;
        public DcMotor backRight;
        public DcMotorEx intake;
        public DcMotorEx flywheel;
        public Servo hood;
        public Servo blocker;
        public Servo flowerIntake;
        public Limelight3A limelight;

        public String frontLeftName = "frontLeft";
        public String frontRightName = "frontRight";
        public String backLeftName = "backLeft";
        public String backRightName = "backRight";
        public String intakeName = "intake";
        public String flywheelName = "flywheel";
        public String hoodName = "hood";
        public String blockerName = "blocker";
        public String flowerIntakeName = "flowerIntake";
        public String limelightName = "limelight";

        public DcMotor.Direction frontLeftDirection = DcMotor.Direction.REVERSE;
        public DcMotor.Direction frontRightDirection = DcMotor.Direction.FORWARD;
        public DcMotor.Direction backLeftDirection = DcMotor.Direction.FORWARD;
        public DcMotor.Direction backRightDirection = DcMotor.Direction.FORWARD;
        public DcMotor.Direction intakeDirection = DcMotorEx.Direction.FORWARD;
        public DcMotorEx.Direction flywheelDirection = DcMotorEx.Direction.REVERSE;

        public PIDFCoefficients teleopFlywheelPIDF = new PIDFCoefficients(150,0,0,37.5); //80, 0, 0, 35
        public PIDFCoefficients autoFlywheelPIDF1 = new PIDFCoefficients(150,0,0,33.5);
        public PIDFCoefficients autoFlywheelPIDF2 = new PIDFCoefficients(150,0,0,31);
        public PIDFCoefficients intakePIDF = new PIDFCoefficients(15, 0, 0, 15);

        public double flowerIntakeRaisedPosition = 0.16;
        public double flowerIntakeLoweredPosition = 0.8106;

        public double blockerOpenPosition = 0.9;
        public double blockerClosedPosition = 0.40;

        public double hoodLowPosition = 1;
        public double hoodHighPosition = 0.63;

        public void initializeHardware(HardwareMap hardwareMap, boolean isAuto){
            frontLeft = hardwareMap.get(DcMotor.class, frontLeftName);
            frontLeft.setDirection(frontLeftDirection);

            frontRight = hardwareMap.get(DcMotor.class, frontRightName);
            frontRight.setDirection(frontRightDirection);

            backLeft = hardwareMap.get(DcMotor.class, backLeftName);
            backLeft.setDirection(backLeftDirection);

            backRight = hardwareMap.get(DcMotor.class, backRightName);
            backRight.setDirection(backRightDirection);

            intake = hardwareMap.get(DcMotorEx.class, intakeName);
            intake.setDirection(intakeDirection);
            intake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, intakePIDF);

            flywheel = hardwareMap.get(DcMotorEx.class, flywheelName);
            flywheel.setDirection(flywheelDirection);

            if (isAuto){
                flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, autoFlywheelPIDF1);
            }
            else{
                flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, teleopFlywheelPIDF);
            }

            hood = hardwareMap.get(Servo.class, hoodName);

            blocker = hardwareMap.get(Servo.class, blockerName);

            flowerIntake = hardwareMap.get(Servo.class, flowerIntakeName);

            //limelight = hardwareMap.get(Limelight3A.class, limelightName);
        }
    }

    public static Commands commands = new Commands();

    public static class Commands {
        public boolean shootRoutineActive = false;
        public double targetRPM = 960;
        public double rpmOffset = 0;

        public Command startIntake = instant(() -> hardware.intake.setPower(1.0));
        public Command startLoader = instant(() -> hardware.intake.setVelocity(500));
        public Command reverseIntake = instant(() -> hardware.intake.setPower(-1.0));
        public Command stopIntakeLoader = instant(() -> {
            hardware.intake.setVelocity(0);
            hardware.intake.setPower(0.0);
        });

        public Command openBlocker = instant(() -> hardware.blocker.setPosition(hardware.blockerOpenPosition));
        public Command closeBlocker = instant(() -> hardware.blocker.setPosition(hardware.blockerClosedPosition));

        public Command raiseFlowerIntake = instant(() -> hardware.flowerIntake.setPosition(hardware.flowerIntakeRaisedPosition));
        public Command lowerFlowerIntake = instant(() -> hardware.flowerIntake.setPosition(hardware.flowerIntakeLoweredPosition));

        public Command switchPIDF(){
            return instant(() -> hardware.flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, hardware.autoFlywheelPIDF2));
        }

        public Command setTargetRPM(double target){
            return instant(() -> targetRPM = target);
        }

        public Command spinFlywheelToRPM(double target){
            return Command.build()
                    .setStart(() -> {
                        hardware.flywheel.setVelocity(target);
                        shootRoutineActive = true;
                    })
                    .setExecute(() -> {
                        hardware.flywheel.setVelocity(target);
                    })
                    .setDone(() -> Math.abs(target - hardware.flywheel.getVelocity()) <= 40);
        }

        public Command stopFlywheel = instant(() -> {
            hardware.flywheel.setVelocity(0);
            shootRoutineActive = false;
        });

        public Command setHoodPosition(double pos){
            return instant(() -> hardware.hood.setPosition(pos));
        }

        public Command waitForShot = Command.build()
                .setDone(() -> (targetRPM + rpmOffset) - hardware.flywheel.getVelocity() > 80);

        public Command waitForFlywheel = Command.build()
                .setDone(() -> Math.abs((targetRPM + rpmOffset) - hardware.flywheel.getVelocity()) <= 20);

        public Command stopShootRoutine =
                stopFlywheel.with(stopIntakeLoader).with(closeBlocker);

        public Command teleOpShootRoutine =
                spinFlywheelToRPM(targetRPM + rpmOffset)
                        .then(openBlocker)

                        //shot 1
                        .then(startLoader)
                        .then(waitForShot)
                        .then(stopIntakeLoader)
                        .then(waitForFlywheel)

                        //shot 2
                        .then(startLoader)
                        .then(waitForShot)
                        .then(stopIntakeLoader)
                        .then(waitForFlywheel)

                        //shot 3
                        .then(startLoader)
                        .then(waitForShot)
                        .then(stopIntakeLoader)
                        .then(waitForFlywheel)

                        //shot 4
                        .then(startIntake)
                        .then(waitForShot)
                        .then(stopIntakeLoader)
                        .then(waitForFlywheel)

                        //just in case
                        .then(startIntake)
                        .then(waitForShot)
                        .then(stopIntakeLoader)

                        .then(stopShootRoutine);

        public Command startShootRoutine =
                spinFlywheelToRPM(targetRPM + rpmOffset)
                        .then(openBlocker)

                        //shot 1
                        .then(startLoader)
                        .then(waitForShot)
                        .then(stopIntakeLoader)
                        .then(waitForFlywheel)

                        //shot 2
                        .then(startLoader)
                        .then(waitForShot)
                        .then(stopIntakeLoader)
                        .then(waitForFlywheel)

                        //shot 3
                        .then(startLoader)
                        .then(waitForShot)
                        .then(stopIntakeLoader)
                        .then(waitForFlywheel)

                        //shot 4
                        .then(startLoader)
                        .then(waitForShot)
                        .then(stopIntakeLoader)

                        .then(stopShootRoutine);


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

        public void setFlywheelAndHood(double dist){
            targetRPM = 1160; //replace with actual function
            //Scheduler.schedule(setHoodPosition(hardware.hoodLowPosition)); //replace with actual function
        }

        public String checkForHiveCell(){
            hardware.limelight.start();
            LLResult result = hardware.limelight.getLatestResult();

            if (result != null && result.isValid()){
                List<Integer> tagIds = new ArrayList<>();

                for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
                    tagIds.add(fiducial.getFiducialId());
                }

                if (tagIds.contains(35) || tagIds.contains(36)){
                    hardware.limelight.pause();
                    return "redLower";
                }
                else if (tagIds.contains(31) || tagIds.contains(32)){
                    hardware.limelight.pause();
                    return "redUpper";
                }
                else if (tagIds.contains(39) || tagIds.contains(40)){
                    hardware.limelight.pause();
                    return "blueLower";
                }
                else if (tagIds.contains(43) || tagIds.contains(44)){
                    hardware.limelight.pause();
                    return "blueUpper";
                }
                else{
                    hardware.limelight.pause();
                    return null;
                }
            }
            else{
                hardware.limelight.pause();
                return null;
            }
        }


        public Command resetBot =
                stopFlywheel
                        .with(closeBlocker)
                        .with(stopIntakeLoader)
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