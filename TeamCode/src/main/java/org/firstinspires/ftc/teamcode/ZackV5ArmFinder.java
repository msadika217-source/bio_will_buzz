package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/*
 * ZackV5ArmFinder - finds DOWN and UP for the two Axon MAX servos that move the V5 flower ramp.
 * Stand-alone: it needs no other V5 file. Same 500-2500 range as V2's flower arm.
 *
 *   AxonLeft  = Expansion Hub servo 2      AxonRight = Control Hub servo 1
 *   DOWN = ramp tip JUST ABOVE the Flower's black base. It must NEVER touch the floor.
 *   UP   = stowed (CAD -115 deg), inside 18 in. NEVER as far as the old -131.5 deg.
 *
 * WHY ONE AT A TIME: both servos move ONE ramp. If their positions disagree they fight each other
 * (buzzing, hot servos, a cracked printed ramp). So you find each servo's numbers ALONE first, with
 * the other one LIMP (no power, it just gets carried along). Only then BOTH, where it works out the
 * mirroring for you from the numbers you saved.
 *
 * Every servo is LIMP until you press a move button. The first press powers it at 0.500, so hold the
 * ramp roughly in the MIDDLE of its travel before the first press.
 *
 * CONTROLS (gamepad 1, this test only)
 *   Share             : next mode: LEFT alone -> RIGHT alone -> BOTH (BOTH only once all 4 are saved)
 *   D-pad UP / DOWN   : +0.01 / -0.01
 *   D-pad RIGHT / LEFT: +0.002 / -0.002   (fine steps near DOWN and UP)
 *   R1 / L1           : +0.05 / -0.05
 *   Triangle          : save this position as UP   (LEFT / RIGHT mode)
 *   Cross             : save this position as DOWN (LEFT / RIGHT mode)
 *   Square            : jump between the saved UP and DOWN at full speed
 *   Circle            : EVERYTHING LIMP right now (if anything strains, buzzes or binds)
 *
 * In BOTH mode the D-pad / bumpers move the RAMP (0% = DOWN, 100% = UP), both servos together, and
 *   Options + D-pad RIGHT / LEFT trims AxonRight by +/-0.002 against AxonLeft, to stop a light buzz.
 *
 * THE STEPS
 *   1. LEFT mode. Find DOWN (Cross) and UP (Triangle) for AxonLeft. Stop just BEFORE anything hits.
 *   2. Share -> RIGHT mode. Same for AxonRight. (AxonLeft goes limp.)
 *   3. Share -> BOTH. Square a few times. Both servos must move the ramp smoothly and sit SILENT at
 *      DOWN and at UP. A hum or buzz while it sits still = they fight: trim AxonRight (Options + D-pad
 *      RIGHT/LEFT) until it goes quiet, or press Circle and redo that servo alone.
 *   4. Send me the "PASTE INTO ZackV5Robot" line.
 */
@TeleOp(name = "ZackV5ArmFinder", group = "V5 Test")
public class ZackV5ArmFinder extends OpMode {

    static final String LEFT_NAME  = "AxonLeft";
    static final String RIGHT_NAME = "AxonRight";
    static final int PWM_MIN_US = 500;
    static final int PWM_MAX_US = 2500;
    static final double START_POS = 0.500;
    static final double TRIM_STEP = 0.002;

    private static final int LEFT = 0, RIGHT = 1, BOTH = 2;
    private static final String[] MODE_NAMES = {"LEFT alone (AxonRight limp)", "RIGHT alone (AxonLeft limp)", "BOTH together"};

    private final ServoImplEx[] servo = new ServoImplEx[2];
    private final String[] name = {LEFT_NAME, RIGHT_NAME};
    private final double[] pos = {START_POS, START_POS};
    private final boolean[] powered = {false, false};
    private final double[] savedUp = {-1, -1};
    private final double[] savedDown = {-1, -1};
    private double rightTrim = 0;          // added to AxonRight's saved numbers in BOTH mode
    private double travel = 1.0;           // BOTH mode: 0 = DOWN, 1 = UP

    private int mode = LEFT;
    private boolean testAtUp = true;
    private String note = "";
    private String missing = "";

    private boolean lastShare, lastUp, lastDown, lastRight, lastLeft, lastRb, lastLb;
    private boolean lastTriangle, lastCross, lastSquare;

    @Override
    public void init() {
        for (int i = 0; i < 2; i++) {
            servo[i] = hardwareMap.tryGet(ServoImplEx.class, name[i]);
            if (servo[i] == null) {
                missing += (missing.isEmpty() ? "" : ", ") + name[i];
                continue;
            }
            servo[i].setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
            servo[i].setPwmDisable();   // limp until you press a move button
        }
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("ZackV5ArmFinder - hold the ramp in the MIDDLE of its travel, then START.");
        telemetry.addLine("Both Axons are LIMP until you press a move button.");
        if (!missing.isEmpty()) telemetry.addData("!! MISSING from config", missing + " <- check Configure Robot names");
        telemetry.update();
    }

    @Override
    public void loop() {
        // ---------------- emergency limp ----------------
        if (gamepad1.circle) {
            powered[0] = powered[1] = false;
            note = "LIMP. Press a move button to power on again.";
        }

        // ---------------- mode ----------------
        if (gamepad1.share && !lastShare) nextMode();
        lastShare = gamepad1.share;

        // ---------------- steps ----------------
        double step = 0;
        boolean trimming = mode == BOTH && gamepad1.options;
        if (gamepad1.dpad_up && !lastUp)       step = 0.01;
        if (gamepad1.dpad_down && !lastDown)   step = -0.01;
        if (gamepad1.right_bumper && !lastRb)  step = 0.05;
        if (gamepad1.left_bumper && !lastLb)   step = -0.05;
        if (gamepad1.dpad_right && !lastRight) {
            if (trimming) rightTrim += TRIM_STEP; else step = 0.002;
        }
        if (gamepad1.dpad_left && !lastLeft) {
            if (trimming) rightTrim -= TRIM_STEP; else step = -0.002;
        }
        lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
        lastRb = gamepad1.right_bumper; lastLb = gamepad1.left_bumper;
        lastRight = gamepad1.dpad_right; lastLeft = gamepad1.dpad_left;

        if (mode == BOTH) {
            if (step != 0) {
                // the same step size, measured along the ramp's whole travel
                if (powered[0] && powered[1]) travel = clamp(travel + step * 2.0);
                powered[0] = powered[1] = true;
                note = "";
            }
            if (powered[0]) {
                pos[LEFT]  = clamp(savedDown[LEFT] + travel * (savedUp[LEFT] - savedDown[LEFT]));
                pos[RIGHT] = clamp(savedDown[RIGHT] + rightTrim + travel * (savedUp[RIGHT] - savedDown[RIGHT]));
            }
        } else if (step != 0) {
            if (powered[mode]) pos[mode] = clamp(pos[mode] + step);   // the first press only powers it on
            powered[mode] = true;
            note = "";
        }

        // ---------------- save ----------------
        if (mode != BOTH) {
            if (gamepad1.triangle && !lastTriangle && powered[mode]) {
                savedUp[mode] = pos[mode];
                note = name[mode] + " UP saved: " + fmt(pos[mode]);
            }
            if (gamepad1.cross && !lastCross && powered[mode]) {
                savedDown[mode] = pos[mode];
                note = name[mode] + " DOWN saved: " + fmt(pos[mode]);
            }
        }
        lastTriangle = gamepad1.triangle;
        lastCross = gamepad1.cross;

        // ---------------- test jump ----------------
        if (gamepad1.square && !lastSquare) {
            testAtUp = !testAtUp;
            if (mode == BOTH) {
                travel = testAtUp ? 1.0 : 0.0;
                powered[0] = powered[1] = true;
                pos[LEFT]  = testAtUp ? savedUp[LEFT] : savedDown[LEFT];
                pos[RIGHT] = (testAtUp ? savedUp[RIGHT] : savedDown[RIGHT]) + rightTrim;
            } else if (savedUp[mode] >= 0 && savedDown[mode] >= 0) {
                pos[mode] = testAtUp ? savedUp[mode] : savedDown[mode];
                powered[mode] = true;
            } else {
                note = "Save UP (Triangle) and DOWN (Cross) for " + name[mode] + " first.";
            }
        }
        lastSquare = gamepad1.square;

        // ---------------- outputs: only this mode's servo(s) get power ----------------
        for (int i = 0; i < 2; i++) {
            if (servo[i] == null) continue;
            boolean on = powered[i] && (mode == BOTH || mode == i);
            if (on) {
                servo[i].setPwmEnable();
                servo[i].setPosition(pos[i]);
            } else {
                servo[i].setPwmDisable();
            }
        }

        // ---------------- screen ----------------
        telemetry.addData("MODE", MODE_NAMES[mode] + "   (Share = next mode)");
        if (!missing.isEmpty()) telemetry.addData("!! MISSING from config", missing);
        if (!note.isEmpty()) telemetry.addLine(note);
        if (mode == BOTH) {
            telemetry.addData("Ramp", "%.0f%% of the way UP (0%% = DOWN, 100%% = UP)", travel * 100);
            telemetry.addData("AxonRight trim", "%+.3f   (Options + D-pad RIGHT/LEFT)", rightTrim);
            telemetry.addLine("Sitting still and humming/buzzing = they FIGHT: trim, or Circle and redo one alone.");
        } else {
            telemetry.addLine("Triangle = save UP | Cross = save DOWN | Square = jump UP/DOWN | Circle = LIMP");
            telemetry.addLine(mode == LEFT ? "DOWN: tip just above the Flower base, NEVER on the floor. UP: stowed (-115 deg)."
                    : "Same targets as AxonLeft: the ramp must end up in the SAME two places.");
        }
        for (int i = 0; i < 2; i++) {
            boolean on = powered[i] && (mode == BOTH || mode == i);
            telemetry.addData(name[i], "%s | now %s | DOWN %s | UP %s", on ? "POWERED" : "limp",
                    fmt(pos[i]), fmt(savedDown[i]), fmt(savedUp[i]));
        }
        telemetry.addLine("");
        telemetry.addLine("PASTE INTO ZackV5Robot: " + pasteLine());
        telemetry.addLine("D-pad +/-0.01 | D-pad R/L +/-0.002 | R1/L1 +/-0.05");
        telemetry.update();
    }

    @Override
    public void stop() {
        for (ServoImplEx s : servo) if (s != null) s.setPwmDisable();
    }

    // ---------------------------------------------------------------------------------------------

    private void nextMode() {
        boolean allSaved = savedUp[LEFT] >= 0 && savedDown[LEFT] >= 0 && savedUp[RIGHT] >= 0 && savedDown[RIGHT] >= 0;
        int next = (mode + 1) % 3;
        if (next == BOTH && !allSaved) {
            next = LEFT;
            note = "BOTH needs DOWN and UP saved for BOTH servos. Back to LEFT.";
        } else {
            note = "";
        }
        if (next == BOTH) {
            // Start BOTH where the ramp already is: from the servo that was just powered.
            int from = powered[RIGHT] ? RIGHT : LEFT;
            double span = savedUp[from] - savedDown[from];
            travel = (powered[from] && Math.abs(span) > 1e-6) ? clamp((pos[from] - savedDown[from]) / span) : 1.0;
            powered[LEFT] = powered[RIGHT] = false;   // power on with the next move or Square
            testAtUp = travel > 0.5;                  // so the first Square goes to the OTHER end
            note = "BOTH: press a move button or Square to power both servos.";
        }
        mode = next;
    }

    private String pasteLine() {
        if (savedDown[LEFT] < 0 || savedUp[LEFT] < 0 || savedDown[RIGHT] < 0 || savedUp[RIGHT] < 0) {
            return "save DOWN and UP for both servos first";
        }
        return String.format("ARM_LEFT_DOWN = %s; ARM_LEFT_UP = %s; ARM_RIGHT_DOWN = %s; ARM_RIGHT_UP = %s;",
                fmt(savedDown[LEFT]), fmt(savedUp[LEFT]),
                fmt(clamp(savedDown[RIGHT] + rightTrim)), fmt(clamp(savedUp[RIGHT] + rightTrim)));
    }

    private static String fmt(double v) { return v < 0 ? "-" : String.format("%.3f", v); }
    private static double clamp(double v) { return Math.max(0.0, Math.min(1.0, v)); }
}