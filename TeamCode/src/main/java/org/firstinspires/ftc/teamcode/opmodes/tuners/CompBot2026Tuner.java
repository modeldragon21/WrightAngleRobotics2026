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
        hardware.initializeHardware(hardwareMap);

        Scheduler.schedule(commands.closeBlocker);
        Scheduler.schedule(commands.stopFlywheel);

        //hardware.flowerIntake.setPosition(0.92);

        //hardware.turretLeft.setPosition(0.0);
        //hardware.turretRight.setPosition(0.0);

        hardware.hood.setPosition(hardware.hoodLowPosition);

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

        if (gamepad1.a){
            Scheduler.schedule(commands.startIntake);
        }
        else{
            Scheduler.schedule(commands.stopIntake);
        }

        if (gamepad1.x){
            Scheduler.schedule(commands.startLoader);
        }
        else{
            Scheduler.schedule(commands.stopLoader);
        }


        if (gamepad1.dpad_left){
            hardware.turretLeft.setPosition(hardware.turretLeft.getPosition() - 0.01);
            hardware.turretRight.setPosition(hardware.turretRight.getPosition() - 0.01);
        }
        if (gamepad1.dpad_right){
            hardware.turretLeft.setPosition(hardware.turretLeft.getPosition() + 0.01);
            hardware.turretRight.setPosition(hardware.turretRight.getPosition() + 0.01);
        }


        /*
        if (gamepad1.dpad_left){
            hardware.blocker.setPosition(hardware.blocker.getPosition() - 0.001);
        }
        if (gamepad1.dpad_right){
            hardware.blocker.setPosition(hardware.blocker.getPosition() + 0.001);
        }

         */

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



        /*
        if (gamepad1.dpad_up){
            hardware.hood.setPosition(hardware.hood.getPosition() - 0.001);
        }
        if (gamepad1.dpad_down){
            hardware.hood.setPosition(hardware.hood.getPosition() + 0.001);
        }

         */




        if (gamepad1.dpad_up){
            Scheduler.schedule(commands.setHoodPosition(hardware.hoodHighPosition));
        }
        if (gamepad1.dpad_down){
            Scheduler.schedule(commands.setHoodPosition(hardware.hoodLowPosition));
        }



        Scheduler.execute();

        telemetry.addData("Blocker Position (A Button/Y Button)", hardware.blocker.getPosition());
        telemetry.addData("Flower Intake Position (D-Pad U/D)", hardware.flowerIntake.getPosition());
        telemetry.addData("Hood", hardware.hood.getPosition());
        telemetry.addLine("Intake: B Button");
        telemetry.addLine();
        telemetry.addData("Flywheel RPM", hardware.flywheel.getVelocity());
        telemetry.addData("Turret:", hardware.turretLeft.getPosition());
    }
}