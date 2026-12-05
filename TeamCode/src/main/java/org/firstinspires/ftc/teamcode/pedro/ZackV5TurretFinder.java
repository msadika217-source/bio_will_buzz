package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.List;

/*
 * ZackV5TurretFinder - FIRST power-up of the V5 turret. Finds:
 *   - the turret direction (so + = LEFT, the same way Pedro's heading turns), and
 *   - TICKS PER DEGREE (from the encoder, so the motor type / gear ratio doesn't need to be known).
 * Stand-alone: it needs no other V5 file.
 *
 *   turret = Expansion Hub motor 3. NO HARD STOP: only software limits protect the wires.
 *   CENTER = 0 deg = the outtake looking FORWARD, toward the flower intake ramp.
 *   The V5 turret is allowed 90 deg LEFT and 90 deg RIGHT of CENTER, never more.
 *
 * !! BEFORE YOU PRESS INIT: turn the turret BY HAND to CENTER. The encoder is zeroed at INIT, so
 * !! "0" = wherever it is then. (Cross re-zeroes it later if you got it wrong.)
 *
 * SAFETY
 *   - Slow on purpose: at most 25% power. Keep a hand near the turret and watch the wires.
 *   - Before both 90s are saved there is NO software limit: YOU are the limit. Let go of the stick
 *     early. After both are saved, it refuses to drive further out than 90 deg.
 *   - The flywheel and intake are not touched.
 *
 * CONTROLS (gamepad 1, this test only)
 *   Left stick LEFT / RIGHT : turn the turret (up to 25% power)
 *   D-pad LEFT / RIGHT      : turn slowly (12% power) for the last few degrees
 *   Cross                   : "the turret is at CENTER now" (re-zero)
 *   Square                  : save "exactly 90 deg LEFT"
 *   Circle                  : save "exactly 90 deg RIGHT"
 *   Triangle (hold)         : drive back to CENTER by itself (only after both 90s are saved)
 *
 * THE STEPS
 *   1. Turret at CENTER by hand, then INIT, then START.
 *   2. Push the stick a LITTLE to the LEFT and watch from ABOVE. Before step 4 the finder does NOT
 *      know which motor way is LEFT, so the turret may turn RIGHT. That is OK: just steer the
 *      other way. The finder works the direction out from your two 90s.
 *   3. Turn it to EXACTLY 90 deg LEFT: the outtake pointing straight out the left side
 *      (use a square / a tile seam). Square to save.
 *   4. Turn it to EXACTLY 90 deg RIGHT. Circle to save.
 *   5. Hold Triangle: it must drive back to CENTER and stop.
 *   6. Send me the "PASTE INTO ZackV5Robot" line, and whether the wires were tight at either 90.
 */
@TeleOp(name = "ZackV5TurretFinder", group = "V5 Test")
public class ZackV5TurretFinder extends OpMode {

    static final String TURRET_NAME = "turret";
    static final DcMotorSimple.Direction TURRET_DIR = DcMotorSimple.Direction.FORWARD;   // same as ZackV5Robot right now
    static final double MAX_POWER  = 0.25;
    static final double SLOW_POWER = 0.12;
    static final double LIMIT_DEG  = 90.0;
    static final double CENTER_KP  = 0.02;    // power per degree, for Triangle only
    static final double CENTER_TOLERANCE_DEG = 1.0;

    private DcMotorEx turret;
    private List<LynxModule> hubs;

    private int zero = 0;                              // encoder ticks at CENTER
    private Integer leftTicks = null, rightTicks = null;   // saved, relative to zero
    private String firstMove = "not moved yet";
    private double peakAmps = 0;
    private boolean pCross, pSq, pCirc;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        turret = hardwareMap.tryGet(DcMotorEx.class, TURRET_NAME);
        if (turret != null) {
            turret.setDirection(TURRET_DIR);
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);   // 0 = CENTER (turret must be there NOW)
            turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            turret.setPower(0);
        }
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("ZackV5TurretFinder: is the turret at CENTER (outtake facing the flower intake ramp)?");
        telemetry.addLine("If not: STOP, turn it there by hand, INIT again. Then START.");
        if (turret == null) telemetry.addLine("!! 'turret' is MISSING from the config (Expansion Hub motor 3).");
        telemetry.update();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        if (turret == null) {
            telemetry.addLine("!! 'turret' is MISSING from the config (Expansion Hub motor 3). Nothing to do.");
            telemetry.update();
            return;
        }

        int ticks = turret.getCurrentPosition() - zero;
        boolean calibrated = leftTicks != null && rightTicks != null && leftTicks != 0 && rightTicks != 0
                && Integer.signum(leftTicks) != Integer.signum(rightTicks);
        // ticks per degree with the sign that makes LEFT positive
        double tpd = calibrated ? (leftTicks - rightTicks) / (2.0 * LIMIT_DEG) : 0;
        double deg = calibrated ? ticks / tpd : Double.NaN;

        // ---- driver input: stick LEFT = turret LEFT ----
        double stick = -gamepad1.left_stick_x;               // + = left
        double cmd = 0;                                       // + = LEFT wanted
        if (Math.abs(stick) > 0.05) cmd = stick * MAX_POWER;
        if (gamepad1.dpad_left)  cmd = SLOW_POWER;
        if (gamepad1.dpad_right) cmd = -SLOW_POWER;

        if (gamepad1.triangle && calibrated) {               // drive back to CENTER
            double err = -deg;                                // + = need to go LEFT
            cmd = Math.abs(err) < CENTER_TOLERANCE_DEG ? 0 : clip(CENTER_KP * err, -MAX_POWER, MAX_POWER);
        }

        // Convert "LEFT wanted" into motor power. Before calibration we don't know which motor way is LEFT,
        // so the stick drives the motor directly (+ motor power = encoder counts UP) and the screen tells you
        // which way that was. After calibration, + = LEFT for real.
        double power;
        if (calibrated) {
            power = tpd > 0 ? cmd : -cmd;
            // software limit: never drive further out past 90
            if (deg >= LIMIT_DEG && cmd > 0) power = 0;
            if (deg <= -LIMIT_DEG && cmd < 0) power = 0;
        } else {
            power = cmd;
        }
        turret.setPower(power);

        // which way did the encoder count when the stick went LEFT? (the first real move)
        if (firstMove.equals("not moved yet") && stick > 0.3 && Math.abs(turret.getVelocity()) > 20) {
            firstMove = turret.getVelocity() > 0
                    ? "stick LEFT -> encoder counts UP (if the turret went RIGHT, fine: steer the other way)"
                    : "stick LEFT -> encoder counts DOWN (if the turret went RIGHT, fine: steer the other way)";
        }

        // ---- buttons ----
        if (gamepad1.cross && !pCross) {                     // re-zero here
            zero = turret.getCurrentPosition();
            leftTicks = rightTicks = null;
        }
        if (gamepad1.square && !pSq) leftTicks = ticks;
        if (gamepad1.circle && !pCirc) rightTicks = ticks;
        pCross = gamepad1.cross; pSq = gamepad1.square; pCirc = gamepad1.circle;

        double amps = turret.getCurrent(CurrentUnit.AMPS);
        peakAmps = Math.max(peakAmps, amps);

        // ---- screen ----
        telemetry.addLine("Stick L/R = turn (25%) | D-pad L/R = slow | Cross = CENTER here | Square = 90 LEFT | Circle = 90 RIGHT | hold Triangle = back to CENTER");
        telemetry.addLine("");
        telemetry.addData("turret", "%d ticks from CENTER | power %.2f | %.0f ticks/s | %.2f A (peak %.2f)",
                ticks, power, turret.getVelocity(), amps, peakAmps);
        telemetry.addData("first move", firstMove);
        telemetry.addData("90 LEFT  (Square)", leftTicks == null ? "not saved" : leftTicks + " ticks");
        telemetry.addData("90 RIGHT (Circle)", rightTicks == null ? "not saved" : rightTicks + " ticks");

        if (leftTicks != null && rightTicks != null && !calibrated) {
            telemetry.addLine("!! LEFT and RIGHT are on the SAME side of CENTER: wrong button, or CENTER is wrong. Cross at CENTER and redo.");
        }
        if (calibrated) {
            double lAbs = Math.abs(leftTicks), rAbs = Math.abs(rightTicks);
            telemetry.addData("ANGLE", "%+.1f deg  (+ = LEFT)%s", deg,
                    Math.abs(deg) >= LIMIT_DEG ? "  AT LIMIT - won't go further" : "");
            telemetry.addData("ticks per degree", "%.3f", Math.abs(tpd));
            if (Math.abs(lAbs - rAbs) / Math.max(lAbs, rAbs) > 0.10) {
                telemetry.addLine("!! LEFT and RIGHT differ by more than 10%: CENTER was off at INIT. Cross at the true CENTER, redo both 90s.");
            }
            String dir = tpd > 0 ? "FORWARD" : "REVERSE";   // with REVERSE, LEFT counts UP
            if (TURRET_DIR == DcMotorSimple.Direction.REVERSE) dir = tpd > 0 ? "REVERSE" : "FORWARD";
            telemetry.addLine("");
            telemetry.addLine(String.format("PASTE INTO ZackV5Robot: TURRET_DIR = %s; TURRET_TICKS_PER_DEG = %.3f;",
                    dir, Math.abs(tpd)));
            telemetry.addLine("(with that direction, LEFT = encoder counts UP = + degrees)");
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (turret != null) turret.setPower(0);
    }

    private static double clip(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }
}