package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Disabled
@TeleOp(name = "DistanceSensorTest", group = "Tuners")
public class DistanceSensorTest extends OpMode {
    public DistanceSensor distanceSensor;

    @Override
    public void init(){
        distanceSensor = hardwareMap.get(DistanceSensor.class, "distanceSensor");
    }

    @Override
    public void loop(){
        double distDetected = distanceSensor.getDistance(DistanceUnit.CM);
        telemetry.addData("Distance Detected", distDetected);
    }
}
