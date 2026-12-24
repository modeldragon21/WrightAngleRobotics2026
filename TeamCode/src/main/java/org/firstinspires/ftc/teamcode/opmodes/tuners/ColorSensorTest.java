package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled
@TeleOp(name = "ColorSensorTest", group = "Tuners")
public class ColorSensorTest extends OpMode {
    ColorDetector colorDetector = new ColorDetector();

    @Override
    public void init(){
        colorDetector.init(hardwareMap);
    }

    @Override
    public void loop(){
        colorDetector.getDetectedColor(telemetry);
    }
}
