package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class ColorDetector {
    public NormalizedColorSensor colorSensor;

    public void init(HardwareMap hardwareMap){
        colorSensor = hardwareMap.get(NormalizedColorSensor.class, "colorSensor");
        colorSensor.setGain(4);
    }

    public enum detectedColor {
        YELLOW,
        NOT_YELLOW
    }

    public detectedColor getDetectedColor(Telemetry telemetry){
        NormalizedRGBA colors = colorSensor.getNormalizedColors();

        float normRed, normGreen, normBlue;
        normRed = colors.red / colors.alpha;
        normGreen = colors.green / colors.alpha;
        normBlue = colors.blue / colors.alpha;

        telemetry.addData("red", normRed);
        telemetry.addData("green", normGreen);
        telemetry.addData("blue", normBlue);

        if (normRed < 2.5 && normGreen < 3 && normBlue < 0.5){
            telemetry.addLine("Detected Color: YELLOW");
            return detectedColor.YELLOW;
        }

        //add if statements here for other colors

        telemetry.addLine("Detected Color: NOT_YELLOW");
        return detectedColor.NOT_YELLOW;
    }
}
