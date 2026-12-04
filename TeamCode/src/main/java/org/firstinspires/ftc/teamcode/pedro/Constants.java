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

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("backRight");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("frontLeft");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    //* last updated 12/2/26*//


    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odoPods");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-4.604190616157111);
        c.yPodOffset.set(1.5632751044325943);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    //12/4/26  9:14 am updated  //

    // Foresight numbers MEASURED ON THIS ROBOT by the Foresight Tuner (AutoTune) on Nov 13, 2026,
    // after the odometry was fixed (pod cables swapped, Pinpoint re-mounted flat, offsets measured).
    // Before this, every number here was the Pedro example robot's, not ours.
    // Re-run the Foresight Tuner if the robot's weight, wheels, drive motors or gearing change.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(1137.650631082137);
                Controller secondaryTranslationalForward = Controller.proportional(420.3315096001283);
                Controller primaryTranslationalLateral = Controller.proportional(1607.3926359580266);
                Controller secondaryTranslationalLateral = Controller.proportional(593.8886286642306);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.6115081331821066));
                c.brake.set(Controller.proportionalFeedforward(0.5197819132047906));

                c.headingFeedback.set(Controller.proportional(5.608371954563523));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06229995581724385, 0.004241632426687528));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0015869869117009884, 0.6537559327763379));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0035944634032438706, -0.036227848468954264));

                c.maxAchievableForwardVelocity.set(3.8183788690562137);
                c.maxAchievableStrafeVelocity.set(0.8645510141404615);
                c.naturalForwardDeceleration.set(35.30696059039521);
                c.naturalStrafeDeceleration.set(67.79322701989224);
            }
    );



    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }






}