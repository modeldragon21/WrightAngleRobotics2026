package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Disabled
@TeleOp(name = "MotorDirectionTest", group = "Tuners")
public class MotorDirectionTuner extends LinearOpMode {
    private ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() {

        // Initialize the hardware variables. Note that the strings used here must correspond
        // to the names assigned during the robot configuration step on the DS or RC devices.
        DcMotor motorA = hardwareMap.get(DcMotor.class, "motorA");
        DcMotor motorB = hardwareMap.get(DcMotor.class, "motorB");
        DcMotor motorX = hardwareMap.get(DcMotor.class, "motorX");
        DcMotor motorY = hardwareMap.get(DcMotor.class, "motorY");

        motorA.setDirection(DcMotorSimple.Direction.FORWARD);
        motorB.setDirection(DcMotorSimple.Direction.FORWARD);
        motorX.setDirection(DcMotorSimple.Direction.FORWARD);
        motorY.setDirection(DcMotorSimple.Direction.FORWARD);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        // run until stop is pressed
        while (opModeIsActive()) {
            double motorAPower = gamepad1.a ? 1.0 : 0.0;  // A gamepad
            double motorBPower = gamepad1.b ? 1.0 : 0.0;  // B gamepad
            double motorXPower = gamepad1.x ? 1.0 : 0.0;  // X gamepad
            double motorYPower = gamepad1.y ? 1.0 : 0.0;  // Y gamepad

            // send power to motors
            motorA.setPower(motorAPower);
            motorB.setPower(motorBPower);
            motorX.setPower(motorXPower);
            motorY.setPower(motorYPower);

            // show elapsed time
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.update();
        }
    }
}