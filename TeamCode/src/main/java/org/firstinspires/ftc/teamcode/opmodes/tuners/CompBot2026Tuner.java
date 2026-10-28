package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.CompBot2026Config;

@TeleOp(name = "CompBot2026Tuner", group = "Biobuzz")
public class CompBot2026Tuner extends OpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;

    @Override
    public void init(){
        hardware.initializeHardware(hardwareMap);

        Scheduler.schedule(commands.closeBlocker);
        Scheduler.schedule(commands.raiseFlowerIntake);
        Scheduler.schedule(commands.stopFlywheel);

        telemetry.addLine("Initialized!");
    }

    @Override
    public void loop(){
        if (gamepad1.b){
            Scheduler.schedule(commands.startIntake);
        }
        else if (!commands.shootRoutineActive){
            Scheduler.schedule(commands.stopIntake);
        }

        /*
        if (gamepad1.dpad_up){
            Scheduler.schedule(commands.setHoodPosition(hardware.hoodHighPosition));
        }
        if (gamepad1.dpad_down){
            Scheduler.schedule(commands.setHoodPosition(hardware.hoodLowPosition));
        }
        */

        if (gamepad1.xWasPressed()){
            Scheduler.schedule(commands.shootRoutine);
        }

        if (gamepad1.dpad_up){
            Scheduler.schedule(commands.raiseFlowerIntake);
        }
        if (gamepad1.dpad_down){
            Scheduler.schedule(commands.lowerFlowerIntake);
        }

        Scheduler.execute();

        telemetry.addData("Blocker Position (A Button/Y Button)", hardware.blocker.getPosition());
        telemetry.addData("Flower Intake Position (D-Pad U/D)", hardware.flowerIntake.getPosition());
        telemetry.addLine("Intake: B Button");
        telemetry.addLine();
        telemetry.addData("Flywheel RPM", hardware.flywheel.getVelocity());
    }
}