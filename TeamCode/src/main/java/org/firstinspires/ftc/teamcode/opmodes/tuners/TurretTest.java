package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.CompBot2026Config;

@TeleOp(name = "TurretTest", group = "Tuners")
public class TurretTest extends OpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;

    @Override
    public void init(){
        Scheduler.reset();
        hardware.initializeHardware(hardwareMap);
        commands.aimTurret(commands.getTurretDegreeAngle(90, 90));
    }

    @Override
    public void loop(){

    }
}
