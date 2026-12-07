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
                Controller primaryTranslationalForward = Controller.proportional(0.38704258990477397);
                Controller secondaryTranslationalForward = Controller.proportional(0.14300189500134097);
                Controller primaryTranslationalLateral = Controller.proportional(0.758034111878608);
                Controller secondaryTranslationalLateral = Controller.proportional(0.28007334929463384);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.010816181740577566));
                c.brake.set(Controller.proportionalFeedforward(0.00919375447949093));

                c.headingFeedback.set(Controller.proportional(7.13734859426439));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06909566117460718, 0.0070545097745614935));

                c.linearBrakeCoefficients.set(Matrix.diag(0.11969944226590115, 0.08977903907882033));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018640295738604322, 0.0016126378146367624));

                c.maxAchievableForwardVelocity.set(88.92025225349241);
                c.maxAchievableStrafeVelocity.set(69.52327992405598);
                c.naturalForwardDeceleration.set(37.78203310453729);
                c.naturalStrafeDeceleration.set(79.07518540836313);
            }
    );



}