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

/*
 * ZackV5Constants - the Pedro Pathing settings for the BIOBUZZ V5 robot (Pedro 3.0.2).
 * Same layout as Constants.java (the V2 robot), which is left alone.
 *
 * Fill it in with Pedro's own tuners, in this order (the Pedro tuning page, the entries named "V5 ..."):
 *   1. "V5 Mecanum Tuner"   -> drive motor names + directions        -> drivetrainConfig below
 *   2. "V5 Pinpoint Tuner"  -> pod type, pod directions, pod offsets  -> localizerConfig below
 *   3. "V5 Tests" -> Localization Test: push / drive the robot, x y heading must follow
 *   4. "V5 Foresight Tuner" -> every number in foresightConfig, then set FORESIGHT_TUNED = true
 *   5. "V5 Tests" -> Line / Curve / Hold tests
 * In Pedro 3.0.2 the Foresight Tuner replaces the old forward-velocity, zero-power-acceleration and
 * PIDF tuners: there are none of those to run.
 */
public class ZackV5Constants {

    // ======================= DRIVE (step 1: "V5 Mecanum Tuner" / "zack v5 motor check") =======================
    // Names = the saved V5 config. Directions = V2's, as a STARTING GUESS (TO CONFIRM).
    // The 10T -> 14T chain does not reverse direction. Wheels turn 1.4x slower than the motors: that only
    // changes the speed numbers the Foresight Tuner measures, nothing here.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");     // Control Hub motor 3
        c.frontRightName.set("frontRight");   // Control Hub motor 1
        c.backLeftName.set("backLeft");       // Control Hub motor 2
        c.backRightName.set("backRight");     // Control Hub motor 0
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);    // TO CONFIRM
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);   // TO CONFIRM
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);     // TO CONFIRM
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);    // TO CONFIRM
        c.manualBrakeMode.set(true);
    });

    // ======================= PINPOINT (step 2: "V5 Pinpoint Tuner") =======================
    // Copy the tuner's results straight in. Until then the pose MOVES the right way at best, it is not accurate.
    //   xPodOffset = how far LEFT of the centre of rotation the FORWARD pod is (in, + = left, - = right)
    //   yPodOffset = how far FORWARD of the centre the SIDEWAYS pod is      (in, + = forward, - = back)
    // The Pinpoint must lie FLAT, sticker up (on V2 it was on its edge and the heading was wrong).
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odoPods");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);   // TO MEASURE: 4-bar or swingarm
        c.xPodOffset.set(0.0);                                                         // TO MEASURE
        c.yPodOffset.set(0.0);                                                         // TO MEASURE
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);           // TO MEASURE
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);           // TO MEASURE
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // ======================= PATH FOLLOWING (step 4: "V5 Foresight Tuner") =======================
    // !! EVERY NUMBER BELOW IS STILL V2's (tuned Nov 13 on the old robot). V5 has a different weight and
    // !! a 1.4x drive reduction, so they are WRONG for V5. They are only here so the settings object is
    // !! complete. Paste the Foresight Tuner's numbers over them, THEN set FORESIGHT_TUNED = true.
    public static final boolean FORESIGHT_TUNED = false;

    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.3736172233916813);     // V2 - REPLACE
        Controller secondaryTranslationalForward = Controller.proportional(0.13804158080715334);  // V2 - REPLACE
        Controller primaryTranslationalLateral = Controller.proportional(0.5614035819125254);     // V2 - REPLACE
        Controller secondaryTranslationalLateral = Controller.proportional(0.20742362253669247);  // V2 - REPLACE

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.013108017587775142));                   // V2 - REPLACE
        c.brake.set(Controller.proportionalFeedforward(0.01114181494960887));                    // V2 - REPLACE

        c.headingFeedback.set(Controller.proportional(5.1258249369253965));                      // V2 - REPLACE
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04937324068355044, 0.004651939302078673));   // V2 - REPLACE

        c.linearBrakeCoefficients.set(Matrix.diag(0.1047090778701528, 0.08730084899176153));     // V2 - REPLACE
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.0016833690488841932, 0.0013298429280909803));     // V2 - REPLACE

        c.maxAchievableForwardVelocity.set(73.39053669062407);    // V2 - REPLACE (V5's will be lower: 1.4x reduction)
        c.maxAchievableStrafeVelocity.set(57.38816004666141);     // V2 - REPLACE
        c.naturalForwardDeceleration.set(29.3927548190953);       // V2 - REPLACE
        c.naturalStrafeDeceleration.set(65.70732264060476);       // V2 - REPLACE
    });
    // =====================================================================================================

    public static Mecanum createDrivetrain(HardwareMap h) {
        return new Mecanum(h, drivetrainConfig);
    }

    public static PinpointLocalizer createLocalizer(HardwareMap h) {
        return new PinpointLocalizer(h, localizerConfig);   // resets the Pinpoint: robot must be STILL
    }

    /** The path-following brain. Refuses to start until the Foresight Tuner has been run on V5. */
    public static Foresight createForesight() {
        if (!FORESIGHT_TUNED) {
            throw new IllegalStateException("ZackV5Constants: foresightConfig still has V2's numbers. Run \"V5 Foresight Tuner\", "
                    + "paste its numbers into foresightConfig, then set FORESIGHT_TUNED = true.");
        }
        return new Foresight(foresightConfig);
    }

    /** A full Pedro Follower for V5 (paths, hold, manual drive). Needs FORESIGHT_TUNED = true. */
    public static Follower create(HardwareMap h) {
        return new Follower(createLocalizer(h), createDrivetrain(h), createForesight());
    }
}