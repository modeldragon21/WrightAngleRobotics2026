package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.CompBot2026Config;

@TeleOp(name = "LimelightTest", group = "Tuners")
public class LimelightTest extends OpMode {
     CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
     CompBot2026Config.Commands commands = CompBot2026Config.commands;

     @Override
     public void init(){
         hardware.initializeHardware(hardwareMap);
         hardware.limelight.pipelineSwitch(0);
         hardware.limelight.start();
     }

     @Override
     public void loop(){
         telemetry.addData("Hive Detected", commands.checkForHiveCell());
     }
}
