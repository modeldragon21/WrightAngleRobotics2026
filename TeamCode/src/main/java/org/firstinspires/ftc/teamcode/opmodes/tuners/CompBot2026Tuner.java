package org.firstinspires.ftc.teamcode.opmodes.tuners;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.CompBot2026Config;

@TeleOp(name = "CompBot2026Tuner", group = "Tuners")
public class CompBot2026Tuner extends OpMode {
    private final CompBot2026Config.Hardware hardware = CompBot2026Config.hardware;
    private final CompBot2026Config.Commands commands = CompBot2026Config.commands;

    @Override
    public void init(){
        hardware.initializeHardware(hardwareMap, false);

        //Scheduler.schedule(commands.closeBlocker);
        Scheduler.schedule(commands.lowerFlowerIntake);
        Scheduler.schedule(commands.stopFlywheel);

        telemetry.addLine("Initialized!");
    }

    @Override
    public void loop(){
        if (gamepad1.bWasPressed()){
            if (hardware.blocker.getPosition() == hardware.blockerOpenPosition){
                Scheduler.schedule(commands.closeBlocker);
            }
            else{
                Scheduler.schedule(commands.openBlocker);
            }
        }


        /*
        if (gamepad1.dpad_up){
            Scheduler.schedule(commands.raiseFlowerIntake);
        }
        if (gamepad1.dpad_down){
            Scheduler.schedule(commands.lowerFlowerIntake);
        }
        */



        /*
        if (gamepad1.dpad_up){
            hardware.flowerIntake.setPosition(hardware.flowerIntake.getPosition() - 0.001);
        }
        if (gamepad1.dpad_down){
            hardware.flowerIntake.setPosition(hardware.flowerIntake.getPosition() + 0.001);
        }

         */


        if (gamepad1.dpad_up){
            hardware.hood.setPosition(hardware.hood.getPosition() - 0.001);
        }
        if (gamepad1.dpad_down){
            hardware.hood.setPosition(hardware.hood.getPosition() + 0.001);
        }

        Scheduler.execute();

        telemetry.addData("Blocker Position (A Button/Y Button)", hardware.blocker.getPosition());
        telemetry.addData("Flower Intake Position (D-Pad U/D)", hardware.flowerIntake.getPosition());
        telemetry.addData("Hood", hardware.hood.getPosition());
        telemetry.addLine("Intake: B Button");
        telemetry.addLine();
        telemetry.addData("Flywheel RPM", hardware.flywheel.getVelocity());
    }
}