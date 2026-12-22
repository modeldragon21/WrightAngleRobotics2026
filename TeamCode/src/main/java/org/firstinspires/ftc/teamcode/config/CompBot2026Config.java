package org.firstinspires.ftc.teamcode.config;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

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
        public DcMotor intake;
        public DcMotorEx loader;
        public DcMotorEx flywheel;
        public Servo hood;
        public Servo blocker;
        public Servo flowerIntake;
        public ServoImplEx turretLeft;
        public ServoImplEx turretRight;
        public Limelight3A limelight;
        public DistanceSensor intakeDistanceSensor;
        public Servo light;

        public String frontLeftName = "frontLeft";
        public String frontRightName = "frontRight";
        public String backLeftName = "backLeft";
        public String backRightName = "backRight";
        public String intakeName = "intake";
        public String loaderName = "loader";
        public String flywheelName = "flywheel";
        public String hoodName = "hood";
        public String blockerName = "blocker";
        public String flowerIntakeName = "flowerIntake";
        public String turretLeftName = "turretLeft";
        public String turretRightName = "turretRight";
        public String limelightName = "limelight";
        public String intakeDistanceSensorName = "distanceSensor";
        public String lightName = "light";

        public DcMotor.Direction frontLeftDirection = DcMotor.Direction.REVERSE;
        public DcMotor.Direction frontRightDirection = DcMotor.Direction.FORWARD;
        public DcMotor.Direction backLeftDirection = DcMotor.Direction.FORWARD;
        public DcMotor.Direction backRightDirection = DcMotor.Direction.FORWARD;
        public DcMotor.Direction intakeDirection = DcMotorEx.Direction.FORWARD;
        public DcMotor.Direction loaderDirection = DcMotor.Direction.REVERSE;
        public DcMotorEx.Direction flywheelDirection = DcMotorEx.Direction.FORWARD;

        public PIDFCoefficients flywheelPIDF = new PIDFCoefficients(150,0,0,14.24);
        public PIDFCoefficients loaderPIDF = new PIDFCoefficients(20, 0, 0, 13.9);

        public double flowerIntakeRaisedPosition = 0.16;
        public double flowerIntakeLoweredPosition = 0.77;

        public double blockerOpenPosition = 0.0;
        public double blockerClosedPosition = 0.4;

        public double hoodLowPosition = 0.095; //0.1633 old
        public double hoodHighPosition = 0.4945; //0.5628 old

        public void initializeHardware(HardwareMap hardwareMap){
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

            loader = hardwareMap.get(DcMotorEx.class, loaderName);
            loader.setDirection(loaderDirection);
            loader.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, loaderPIDF);

            flywheel = hardwareMap.get(DcMotorEx.class, flywheelName);
            flywheel.setDirection(flywheelDirection);
            flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, flywheelPIDF);

            hood = hardwareMap.get(Servo.class, hoodName);

            blocker = hardwareMap.get(Servo.class, blockerName);

            flowerIntake = hardwareMap.get(Servo.class, flowerIntakeName);

            PwmControl.PwmRange turretServoRange = new PwmControl.PwmRange(500, 2500);

            turretLeft = hardwareMap.get(ServoImplEx.class, turretLeftName);
            turretLeft.setPwmRange(turretServoRange);

            turretRight = hardwareMap.get(ServoImplEx.class, turretRightName);
            turretRight.setPwmRange(turretServoRange);

            intakeDistanceSensor = hardwareMap.get(DistanceSensor.class, intakeDistanceSensorName);

            light = hardwareMap.get(Servo.class, lightName);

            limelight = hardwareMap.get(Limelight3A.class, limelightName);
        }
    }

    public static Commands commands = new Commands();

    public static class Commands {
        public boolean shootRoutineActive = false;
        public boolean flywheelOn = false;
        public double targetRPM = 960;
        public double rpmOffset = 0;
        public double hoodOffset = 0;
        public double turretOffset = 0;

        public Command startIntake = instant(() -> {
            hardware.intake.setPower(1);
        });
        public Command stopIntake = instant(() -> {
            hardware.intake.setPower(0);
        });
        public Command reverseIntake = instant(() -> {
            hardware.intake.setPower(-1);
        });

        public Command startLoader = instant(() -> {
            hardware.loader.setVelocity(1200);
        });
        public Command runLoaderAtVelocity(double vel){
            return instant(() -> hardware.loader.setVelocity(vel));
        }
        public Command stopLoader = instant(() -> {
            hardware.loader.setVelocity(0);
        });
        public Command reverseLoader = instant(() -> {
            hardware.loader.setVelocity(-1200);
        });


        public Command openBlocker = instant(() -> hardware.blocker.setPosition(hardware.blockerOpenPosition));
        public Command closeBlocker = instant(() -> hardware.blocker.setPosition(hardware.blockerClosedPosition));

        public Command raiseFlowerIntake = instant(() -> {
            hardware.flowerIntake.setPosition(hardware.flowerIntakeRaisedPosition);
        });
        public Command lowerFlowerIntake = instant(() -> {
            hardware.flowerIntake.setPosition(hardware.flowerIntakeLoweredPosition);
        });

        public Command startFlywheel = Command.build()
                    .setStart(() -> {
                        hardware.flywheel.setVelocity(targetRPM + rpmOffset);
                        shootRoutineActive = true;
                        flywheelOn = true;
                    })
                    .setExecute(() -> {
                        hardware.flywheel.setVelocity(targetRPM + rpmOffset);
                    })
                    .setDone(() -> Math.abs((targetRPM + rpmOffset) - hardware.flywheel.getVelocity()) <= 20);

        public Command updateFlywheel = instant(() -> hardware.flywheel.setVelocity(targetRPM + rpmOffset));

        public Command stopFlywheel = instant(() -> {
            hardware.flywheel.setVelocity(0);
            shootRoutineActive = false;
            flywheelOn = false;
        });

        public Command changeRPMOffset(double modifier){
            return instant(() -> rpmOffset += modifier);
        }

        public Command changeHoodOffset(double modifier){
            return instant(() -> hoodOffset += modifier);
        }

        public Command changeTurretOffset(double degreesModifier){
            return instant(() -> turretOffset += degreesModifier);
        }

        public String getTarget(String alliance, double yPos){
            if (alliance.equals("blue")){
                //figure out target (blue)
                if (yPos < 50){
                    return "Blue Lower";
                }
                else if (yPos > 91){
                    return "Blue Upper";
                }
                else{
                    return null;
                }
            }
            else {
                //figure out target (red)
                if (yPos < 50) {
                    return "Red Lower";
                } else if (yPos > 91) {
                    return "Red Upper";
                }
                else {
                    return null;
                }
            }
        }

        public Command setHoodPosition(double pos){
            return instant(() -> hardware.hood.setPosition(pos));
        }

        public void aimTurret(double degreeAngle){
            double servoAngle = degreeAngle / 355;

            hardware.turretLeft.setPosition(servoAngle);
            hardware.turretRight.setPosition(servoAngle);
        }

        public double getTurretDegreeAngle(double angleToTarget, double robotHeading){
            double degreeAngle = ((90 - angleToTarget) + robotHeading) + turretOffset;

            if (degreeAngle > 340){
                degreeAngle = 340;
            }
            if (degreeAngle < 10){
                degreeAngle = 10;
            }

            return 355 - degreeAngle;
        }

        public void setFlywheelAndHood(double dist){
            targetRPM = 0.0379 * Math.pow(dist, 2) + 1.55 * dist + 1438; //old: (-0.0303 * Math.pow(dist, 2)) + (6.52 * dist) + 1260

            double hoodPos = -0.00000235 * Math.pow(dist, 3) + 0.000374 * Math.pow(dist, 2) - 0.0214 * dist + 0.724;
            if (hoodPos > hardware.hoodHighPosition){
                hoodPos = hardware.hoodHighPosition;
            }
            if (hoodPos < hardware.hoodLowPosition){
                hoodPos = hardware.hoodLowPosition;
            }
            hardware.hood.setPosition(hoodPos + hoodOffset);
        }

        public Command startShootRoutine =
                openBlocker
                        .then(startLoader).with(startIntake);

        public Command stopShootRoutine =
                stopIntake.with(stopLoader).with(closeBlocker);

        public Command resetBot =
                stopFlywheel
                        .with(closeBlocker)
                        .with(stopIntake)
                        .with(stopLoader)
                        .with(raiseFlowerIntake)
                        .with(setHoodPosition(hardware.hoodLowPosition));

        public boolean intakeFull(){
            return hardware.intakeDistanceSensor.getDistance(DistanceUnit.CM) < 5;
        }

        public String checkForHiveCell(){
            LLResult result = hardware.limelight.getLatestResult();

            if (result != null && result.isValid()){
                List<Integer> tagIds = new ArrayList<>();

                for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
                    tagIds.add(fiducial.getFiducialId());
                }

                if (tagIds.contains(35) || tagIds.contains(36)){
                    return "redLower";
                }
                else if (tagIds.contains(31) || tagIds.contains(32)){
                    return "redUpper";
                }
                else if (tagIds.contains(39) || tagIds.contains(40)){
                    return "blueLower";
                }
                else if (tagIds.contains(43) || tagIds.contains(44)){
                    return "blueUpper";
                }
                else{
                    return null;
                }
            }
            else{
                return null;
            }
        }
    }

    public static Field field = new Field();

    public static class Field {
        public double blueTargetUpperX = 84.0;
        public double blueTargetUpperY = 82;

        public double blueTargetLowerX = 84.0;
        public double blueTargetLowerY = 58;

        public double redTargetUpperX = 57.8;
        public double redTargetUpperY = 83.5;

        public double redTargetLowerX = 57.8;
        public double redTargetLowerY = 58;

        public Pose blueRelocalizePointUp = new Pose(83.25, 5.75, Math.toRadians(180));
        public Pose blueRelocalizePointLeft = new Pose(133.5, 5.75, Math.toRadians(180));
        public Pose blueRelocalizePointDown = new Pose(133.5, 85.5, Math.toRadians(180));
        public Pose blueRelocalizePointRight = new Pose(133.5, 135.75, Math.toRadians(180));

        public Pose redRelocalizePointUp = new Pose(58.25, 135.75, Math.toRadians(0));
        public Pose redRelocalizePointLeft = new Pose(8, 135.75, Math.toRadians(0));
        public Pose redRelocalizePointDown = new Pose(8, 56, Math.toRadians(0));
        public Pose redRelocalizePointRight = new Pose(8, 5.75, Math.toRadians(0));
    }
}