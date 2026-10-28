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
                Controller primaryTranslationalForward = Controller.proportional(0.5040846897311428);
                Controller secondaryTranslationalForward = Controller.proportional(0.18624582346467836);
                Controller primaryTranslationalLateral = Controller.proportional(1.3633091189106215);
                Controller secondaryTranslationalLateral = Controller.proportional(0.5037062911469079);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.015117521220376417));
                c.brake.set(Controller.proportionalFeedforward(0.012849893037319954));

                c.headingFeedback.set(Controller.proportional(7.85383503962079));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06170864980591996, 0.004205018348951501));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10653347534604421, 0.05132406675884525));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013783652378040823, 0.0021833146462066346));

                c.maxAchievableForwardVelocity.set(68.93721606338963);
                c.maxAchievableStrafeVelocity.set(52.3909254912082);
                c.naturalForwardDeceleration.set(38.7223852321134);
                c.naturalStrafeDeceleration.set(76.43283110247988);
            }
    );
}