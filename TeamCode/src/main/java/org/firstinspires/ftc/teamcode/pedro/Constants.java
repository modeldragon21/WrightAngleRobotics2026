package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.CompBot2026Config;

public class Constants {
    public static CompBot2026Config.Hardware hardware = new CompBot2026Config.Hardware();

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set(hardware.frontLeftName);
        c.frontRightName.set(hardware.frontRightName);
        c.backLeftName.set(hardware.backLeftName);
        c.backRightName.set(hardware.backRightName);
        c.frontLeftDirection.set(hardware.frontLeftDirection);
        c.frontRightDirection.set(hardware.frontRightDirection);
        c.backLeftDirection.set(hardware.backLeftDirection);
        c.backRightDirection.set(hardware.backRightDirection);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(2.618762939933717);
        c.yPodOffset.set(-1.8515185859259657);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.32834976151217393);
                Controller secondaryTranslationalForward = Controller.proportional(0.12131646321153372);
                Controller primaryTranslationalLateral = Controller.proportional(0.4748188000981094);
                Controller secondaryTranslationalLateral = Controller.proportional(0.17543285924424576);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.0137615002176705));
                c.brake.set(Controller.proportionalFeedforward(0.011697275185019925));

                c.headingFeedback.set(Controller.proportional(3.994521810587297));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05466411450828348, 0.005728378655432169));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09811306016840936, 0.040042524516015116));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013836670515140915, 0.0023969715762523114));

                c.maxAchievableForwardVelocity.set(75.44960270955715);
                c.maxAchievableStrafeVelocity.set(57.68280519379054);
                c.naturalForwardDeceleration.set(41.917975361053976);
                c.naturalStrafeDeceleration.set(74.94347030498143);

                //c.maxVelocityConstraint.set(15.0); //remove when ready to go fast again
            }
    );
}