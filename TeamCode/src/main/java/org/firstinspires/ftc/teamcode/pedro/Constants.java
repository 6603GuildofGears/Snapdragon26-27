package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;

public class Constants {
  
   public static Follower create(HardwareMap h) {
    return new Follower(
        new PinpointLocalizer(h, localizerConfig),
        new Mecanum(h, drivetrainConfig),
        new Foresight(foresightConfig)
    );
}

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
    c.frontLeftName.set("frontLeftMotor");
    c.frontRightName.set("frontRightMotor");
    c.backLeftName.set("backLeftMotor");
    c.backRightName.set("backRightMotor");
    c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
    c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
    c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
    c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
});


public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
    c.name.set("pinpoint");
    c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
    c.xPodOffset.set(4.577135701817791);
    c.yPodOffset.set(4.147852499653974);
    c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
    c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
    c.globalDistanceUnit.set(DistanceUnit.INCH);
    c.offsetUnits.set(DistanceUnit.INCH);
});


public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.37977148999216953);
                Controller secondaryTranslationalForward = Controller.proportional(0.14031541787100152);
                Controller primaryTranslationalLateral = Controller.proportional(0.7491958853696934);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2768078607613516);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.010791145953098399));
                c.brake.set(Controller.proportionalFeedforward(0.00917247406013364));

                c.headingFeedback.set(Controller.proportional(7.005339283749148));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06284167392406738, 0.007799840978556044));

                c.linearBrakeCoefficients.set(Matrix.diag(0.13453736797110008, 0.17844946551745702));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0011456491115758244, -0.001155537735371319));

                c.maxAchievableForwardVelocity.set(80.62362343079747);
                c.maxAchievableStrafeVelocity.set(64.47634188089657);
                c.naturalForwardDeceleration.set(54.26400141975929);
                c.naturalStrafeDeceleration.set(77.44900801091138);
            }
    );



}