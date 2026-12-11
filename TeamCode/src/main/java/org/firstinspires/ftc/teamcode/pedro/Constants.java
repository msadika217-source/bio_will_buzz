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

    // Mecanum Tuner on V5, Dec 11 2026: these names and directions were confirmed (no change).


    // Pinpoint Tuner on V5, Dec 11 2026 (forward pod in X, strafe pod in Y).
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odoPods");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.144427021657388);
        c.yPodOffset.set(-3.58578569307102);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // Foresight Tuner (AutoTune) on V5, Dec 11 2026, after the Mecanum and Pinpoint Tuners.
    // Replaces the V2 robot's Nov 13 numbers. Re-run it if the robot's weight, wheels, drive motors or gearing change.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.4144636944452943);
                Controller secondaryTranslationalForward = Controller.proportional(0.1531332604236555);
                Controller primaryTranslationalLateral = Controller.proportional(0.858828933561691);
                Controller secondaryTranslationalLateral = Controller.proportional(0.3173143426192946);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013825487848518513));
                c.brake.set(Controller.proportionalFeedforward(0.011751664671240737));

                c.headingFeedback.set(Controller.proportional(6.442367636768));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.056976984806303664, 0.005570471441951389));

                c.linearBrakeCoefficients.set(Matrix.diag(0.09720692897038925, 0.040594092400155914));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0020585604256965016, 0.0024538508566388163));

                c.maxAchievableForwardVelocity.set(72.73208927787445);
                c.maxAchievableStrafeVelocity.set(56.369023365691916);
                c.naturalForwardDeceleration.set(28.273395992842158);
                c.naturalStrafeDeceleration.set(67.12476536801978);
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