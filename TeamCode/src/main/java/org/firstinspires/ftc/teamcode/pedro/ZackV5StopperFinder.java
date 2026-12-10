package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/*
 * ZackV5StopperFinder - finds CLOSED and OPEN for the V5 stopper servo.
 * Stand-alone: it needs no other file. Same 500-2500 range as the 4 TeleOps (BioWillBuzzRed/Blue,
 * BioBuzzred2players, Biobuzzblue2players) - the numbers only work with that range.
 *
 *   stopper = Expansion Hub servo 5
 *   CLOSED  = the arm ACROSS the transfer path, so a Pollen stops against it and cannot reach the flywheel.
 *   OPEN    = the arm swung fully OUT of the path, so a Pollen passes without touching it.
 *
 * The V5 mount is NEW, so none of V2's stopper numbers (0.100 / 0.450) mean anything here.
 * MEASURED Dec 5: CLOSED 0.630, OPEN 0.370 (already saved below; Square jumps between them).
 * !! The stopper has been MOVED since: those old numbers may now push the arm into something.
 * !! Don't run the TeleOps until the new numbers are in them (they move the stopper to CLOSED at START).
 *
 * SAFETY
 *   - This test powers NO motor. Keep the flywheel and the intake OFF the whole time.
 *   - The arm swings close to the flywheel and the rollers: stop every move just BEFORE the arm
 *     touches anything. A servo pushing into a part buzzes and heats up: press Circle at once.
 *   - The servo is LIMP until the first move press. That press powers it at CLOSED (0.630) and it SNAPS there
 *     at full speed. Keep fingers out of the arm's path before the first press.
 *
 * CONTROLS (gamepad 1, this test only)
 *   D-pad UP / DOWN   : +0.01 / -0.01
 *   D-pad RIGHT / LEFT: +0.002 / -0.002   (fine steps at the ends)
 *   R1 / L1           : +0.05 / -0.05
 *   Cross             : save this position as CLOSED
 *   Triangle          : save this position as OPEN
 *   Square            : jump between the saved CLOSED and OPEN at full speed
 *   Circle            : LIMP right now
 *
 * THE STEPS
 *   1. Press D-pad UP once (powers it at the OLD CLOSED 0.630). If it buzzes or hits something there,
 *      press Circle at once, move the arm off it by hand, then step with D-pad DOWN / UP from there.
 *   2. Move to CLOSED: arm across the path. Drop a Pollen in from the intake side by hand: it must
 *      stop on the arm. Cross to save.
 *   3. Move to OPEN: arm fully clear. The Pollen must pass without touching it. Triangle to save.
 *   4. Square 5-6 times: it must swing freely, hit NOTHING, and sit silent at both ends.
 *   5. Send me the "NEW STOPPER NUMBERS" line (or a photo of the screen).
 */
@TeleOp(name = "ZackV5StopperFinder", group = "V5 Test")
public class ZackV5StopperFinder extends OpMode {

    static final String STOPPER_NAME = "stopper";
    static final int PWM_MIN_US = 500;
    static final int PWM_MAX_US = 2500;
    // Measured Dec 5 (same numbers as the TeleOps). The finder starts with them saved, so Square works
    // right away. The stopper has been moved, so re-measure both.
    static final double STOPPER_CLOSED = 0.630;
    static final double STOPPER_OPEN   = 0.370;
    static final double START_POS = STOPPER_CLOSED;   // the first press powers it at CLOSED

    private ServoImplEx stopper;
    private double pos = START_POS;
    private boolean powered = false;
    private double closed = STOPPER_CLOSED, open = STOPPER_OPEN;
    private boolean atOpen = false;

    // edge detection
    private boolean pUp, pDown, pRight, pLeft, pR1, pL1, pCross, pTri, pSq, pCirc;

    @Override
    public void init() {
        stopper = hardwareMap.tryGet(ServoImplEx.class, STOPPER_NAME);
        if (stopper != null) {
            stopper.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
            stopper.setPwmDisable();   // limp until the first move press
        }
        telemetry.addLine("ZackV5StopperFinder ready. Flywheel and intake OFF. Fingers clear of the arm.");
        if (stopper == null) telemetry.addLine("!! '" + STOPPER_NAME + "' is MISSING from the config (Expansion Hub servo 5).");
        telemetry.update();
    }

    @Override
    public void start() {
        if (stopper != null) stopper.setPwmDisable();
    }

    @Override
    public void loop() {
        if (stopper == null) {
            telemetry.addLine("!! '" + STOPPER_NAME + "' is MISSING from the config (Expansion Hub servo 5). Nothing to do.");
            telemetry.update();
            return;
        }

        double step = 0;
        if (gamepad1.dpad_up && !pUp) step = 0.01;
        if (gamepad1.dpad_down && !pDown) step = -0.01;
        if (gamepad1.dpad_right && !pRight) step = 0.002;
        if (gamepad1.dpad_left && !pLeft) step = -0.002;
        if (gamepad1.right_bumper && !pR1) step = 0.05;
        if (gamepad1.left_bumper && !pL1) step = -0.05;

        if (step != 0) {
            if (powered) pos = clip(pos + step);   // first press only powers it at START_POS
            power();
        }

        if (gamepad1.cross && !pCross && powered) closed = pos;
        if (gamepad1.triangle && !pTri && powered) open = pos;

        if (gamepad1.square && !pSq) {
            if (Double.isNaN(closed) || Double.isNaN(open)) {
                // nothing to jump between yet
            } else {
                atOpen = !atOpen;
                pos = atOpen ? open : closed;
                power();
            }
        }

        if (gamepad1.circle && !pCirc) {
            stopper.setPwmDisable();
            powered = false;
        }

        pUp = gamepad1.dpad_up; pDown = gamepad1.dpad_down; pRight = gamepad1.dpad_right; pLeft = gamepad1.dpad_left;
        pR1 = gamepad1.right_bumper; pL1 = gamepad1.left_bumper;
        pCross = gamepad1.cross; pTri = gamepad1.triangle; pSq = gamepad1.square; pCirc = gamepad1.circle;

        // ---- screen ----
        telemetry.addData("stopper", powered ? String.format("POWERED | now %.3f", pos) : String.format("LIMP (a D-pad / bumper press powers it at %.3f)", pos));
        telemetry.addData("CLOSED (Cross)", Double.isNaN(closed) ? "not saved" : String.format("%.3f", closed));
        telemetry.addData("OPEN (Triangle)", Double.isNaN(open) ? "not saved" : String.format("%.3f", open));
        if (!Double.isNaN(closed) && !Double.isNaN(open)) {
            telemetry.addData("Swing", "%.3f  (Square jumps between them; now at %s)", Math.abs(open - closed), atOpen ? "OPEN" : "CLOSED");
            if (Math.abs(open - closed) < 0.05) telemetry.addLine("!! CLOSED and OPEN are very close - check the arm really clears the path.");
        }
        telemetry.addLine("Buzzing while sitting still = pushing into something: Circle, then back off 0.01.");
        telemetry.addLine("");
        telemetry.addLine(String.format("NEW STOPPER NUMBERS (for the 4 TeleOps): STOPPER_CLOSED = %s; STOPPER_OPEN = %s;",
                Double.isNaN(closed) ? "?" : String.format("%.3f", closed),
                Double.isNaN(open) ? "?" : String.format("%.3f", open)));
        telemetry.addLine("D-pad +/-0.01 | D-pad R/L +/-0.002 | R1/L1 +/-0.05 | Cross CLOSED | Triangle OPEN | Square jump | Circle LIMP");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (stopper != null) stopper.setPwmDisable();
    }

    private void power() {
        stopper.setPwmEnable();
        stopper.setPosition(pos);
        powered = true;
    }

    private static double clip(double v) { return Math.max(0, Math.min(1, v)); }
}