package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "FlywheelPIDFTuner", group = "Tuners")
public class FlywheelPIDFTuner extends OpMode {
    public DcMotorEx flywheel;
    public DcMotorEx flywheel2;

    public double highVelocity = 1160;
    public double lowVelocity = 960;
    double currentTargetVelocity = highVelocity;

    double F = 21; //27
    double P = 10; //50

    double[] stepSizes = {10.0, 1.0, 0.1, 0.01, 0.001, 0.0001};
    int stepIndex = 0;

    public void init(){
        //set up flywheel motor
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel2 = hardwareMap.get(DcMotorEx.class, "flywheel2");

        flywheel.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        flywheel2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        flywheel.setDirection(DcMotorEx.Direction.REVERSE);
        flywheel2.setDirection(DcMotorEx.Direction.REVERSE);

        //set starting coefficients
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0.0, 0.0, F);
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        flywheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        telemetry.addLine("Initialized!");
    }

    public void loop(){
        //toggle low and high target velocity
        if (gamepad1.yWasPressed()){
            if (currentTargetVelocity == highVelocity){
                currentTargetVelocity = lowVelocity;
            }
            else{
                currentTargetVelocity = highVelocity;
            }
        }

        //change step size
        if (gamepad1.bWasPressed()){
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        //change F
        if (gamepad1.dpadLeftWasPressed()){
            F += stepSizes[stepIndex];
        }
        if (gamepad1.dpadRightWasPressed()){
            F -= stepSizes[stepIndex];
        }

        //change P
        if (gamepad1.dpadDownWasPressed()){
            P += stepSizes[stepIndex];
        }
        if (gamepad1.dpadUpWasPressed()){
            P -= stepSizes[stepIndex];
        }

        if (gamepad1.leftBumperWasPressed()){
            if (currentTargetVelocity == highVelocity){
                highVelocity -= 20;
                currentTargetVelocity = highVelocity;
            }
            else{
                lowVelocity -= 20;
                currentTargetVelocity = lowVelocity;
            }
        }
        if (gamepad1.rightBumperWasPressed()){
            if (currentTargetVelocity == highVelocity){
                highVelocity += 20;
                currentTargetVelocity = highVelocity;
            }
            else{
                lowVelocity += 20;
                currentTargetVelocity = lowVelocity;
            }
        }

        //set new coefficients
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0.0, 0.0, F);
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        flywheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        //set new velocity
        flywheel.setVelocity(currentTargetVelocity);
        flywheel2.setVelocity(currentTargetVelocity);

        //get actual velocity from motor
        double currentVelocity = flywheel.getVelocity();

        //calculate error
        double error = currentTargetVelocity - currentVelocity;

        telemetry.addData("Target Velocity", currentTargetVelocity);
        telemetry.addData("Current Velocity", "%.2f", currentVelocity);
        telemetry.addData("Error", "%.2f", error);
        telemetry.addLine("------------------------------");
        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)", P);
        telemetry.addData("Tuning F", "%.4f (D-Pad L/R)", F);
        telemetry.addData("Step Size", "%.4f (B Button)", stepSizes[stepIndex]);
    }
}