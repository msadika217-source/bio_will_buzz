package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.List;

/*
 * ZackIntakeOuttakeTest - tests the two intake motors and the flywheel on the V5 robot.
 * Stand-alone: it needs no other V5 file. Shows on the Driver Hub as "ZackIntakeOuttakeTest".
 *
 * Motors (Expansion Hub, names exactly as in the config):
 *   intake  (port 0) + intake2 (port 1): ONE shared rod. They MUST turn it the same way, or they fight.
 *   outtake (port 2): flywheel. "outtake2" is used too if it is in the config (same power).
 *
 * CONTROLS (gamepad 1) - the SAME buttons as zack code (AxonTeleOp) on V2:
 *   HOLD Square       : intake + intake2 IN, 100% power (exactly 1.0, the instant you press it)
 *   HOLD Circle       : intake + intake2 OUT (reverse), 100% power
 *   R1 (right bumper) : flywheel ON
 *   D-pad DOWN        : flywheel OFF
 * Test only (V2 used nothing here):
 *   D-pad RIGHT / LEFT: flywheel power +/- 0.05 (starts at 0.30). V2 held a set RPM with its PIDF; V5's
 *                       flywheel PIDF is not tuned yet, so this test sets the power instead.
 *   Options           : clear the peak readings
 *
 * NO RAMP: the intake goes straight to 1.0 in one step. Any spin-up you still see is the rod,
 * chains and wheels getting up to speed - that is physics, not the code.
 *
 * BATTERY, like V2: the intake always gets exactly 1.0 (V2's intake did too). The flywheel gets
 *   power x (12 V / battery voltage), never more than 1.0 (V2's Flywheel class did this), so it
 *   acts the same on a full or a tired battery. Below 12 V nothing in code can add voltage: charge it.
 *
 * NO STALL CUT-OFF: the intake keeps full power for as long as you hold the button, even when the rod
 * has stopped (transfer full or jammed). Let go as soon as it stops turning: a stalled motor heats up fast.
 *
 * THE STEPS
 *   1. Pollen out. Hold Square: the rod must pull IN, smoothly, no buzzing.
 *      "same way?" must say YES (both encoders sit on the same rod).
 *   2. Hold Circle: the rod must turn the other way.
 *   3. Pollen in. Hold Square until the transfer is full. Write down the PEAK amps of each intake
 *      when it stalls with 4 held: that sets the stall threshold (the brief's starting guess is 4 A).
 *   4. R1: flywheel on at 0.30. D-pad DOWN turns it off. Raise the power with D-pad RIGHT and read the
 *      RPM: that is the motor's RPM (28 ticks per motor turn).
 */
@TeleOp(name = "ZackIntakeOuttakeTest", group = "V5 Test")
public class ZackIntakeOuttakeTest extends OpMode {

    // ---- directions: change these after the test, then the next run starts right ----
    static final DcMotorSimple.Direction INTAKE_DIR   = DcMotorSimple.Direction.REVERSE;   // Dec 4 test: was backwards
    static final DcMotorSimple.Direction INTAKE2_DIR  = DcMotorSimple.Direction.REVERSE;   // Dec 4: was backwards
    static final DcMotorSimple.Direction OUTTAKE_DIR  = DcMotorSimple.Direction.REVERSE;   // Dec 4 test: was backwards
    static final DcMotorSimple.Direction OUTTAKE2_DIR = DcMotorSimple.Direction.FORWARD;

    static final double INTAKE_POWER        = 1.00;   // full power, no ramp
    static final double OUTTAKE_START_POWER = 0.30;
    static final double POWER_STEP          = 0.05;
    static final double TICKS_PER_MOTOR_REV = 28.0;   // goBILDA 5202/3/4 and 5000-0002-4008, at the motor shaft
    static final double NOMINAL_VOLTAGE     = 12.0;   // motors act as if the battery is always this
    static final double VOLTAGE_SMOOTHING   = 0.2;    // like V2's Battery: smooths the reading so power doesn't jitter

    static final double MOVING_TICKS_S = 50.0;   // rod faster than this = turning (for the "same way?" line)

    private DcMotorEx intake, intake2, outtake, outtake2;
    private List<LynxModule> hubs;
    private String missing = "";

    private double outtakePower = OUTTAKE_START_POWER;
    private boolean flywheelOn = false;
    private String note = "";

    private double volts = 0;                    // smoothed battery voltage
    private double peakIntakeA = 0, peakIntake2A = 0, peakOuttakeA = 0, peakRpm = 0;

    private boolean lastOptions;
    private boolean lastLeft, lastRight;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        intake   = motor("intake",   INTAKE_DIR,   DcMotor.ZeroPowerBehavior.FLOAT, true);
        intake2  = motor("intake2",  INTAKE2_DIR,  DcMotor.ZeroPowerBehavior.FLOAT, true);
        outtake  = motor("outtake",  OUTTAKE_DIR,  DcMotor.ZeroPowerBehavior.FLOAT, true);
        outtake2 = motor("outtake2", OUTTAKE2_DIR, DcMotor.ZeroPowerBehavior.FLOAT, false);  // optional
        // FLOAT on the intakes: the motor that is NOT being tested spins freely instead of braking the rod.
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("ZackIntakeOuttakeTest - POLLEN OUT for steps 1-2, then START");
        if (!missing.isEmpty()) telemetry.addData("!! MISSING from config", missing + " <- check Configure Robot names");
        telemetry.addData("outtake2", outtake2 == null ? "not fitted (one flywheel motor)" : "found: gets the same power");
        telemetry.update();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        // ---------------- buttons ----------------
        boolean in      = gamepad1.square;
        boolean reverse = gamepad1.circle && !in;     // Square wins if both are held
        boolean intakeWanted = in || reverse;

        // Flywheel: the V2 buttons. R1 on, D-pad DOWN off.
        if (gamepad1.right_bumper) flywheelOn = true;
        if (gamepad1.dpad_down)    flywheelOn = false;
        if (gamepad1.dpad_right && !lastRight) outtakePower = clip(outtakePower + POWER_STEP, POWER_STEP, 1.0);
        if (gamepad1.dpad_left && !lastLeft)   outtakePower = clip(outtakePower - POWER_STEP, POWER_STEP, 1.0);
        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;

        if (gamepad1.options && !lastOptions) {
            peakIntakeA = peakIntake2A = peakOuttakeA = peakRpm = 0;
            note = "Peaks cleared.";
        }
        lastOptions = gamepad1.options;

        // ---------------- readings ----------------
        double raw = 0;
        for (VoltageSensor v : hardwareMap.getAll(VoltageSensor.class)) {
            double x = v.getVoltage();
            if (x > 5.0 && (raw == 0 || x < raw)) raw = x;   // lowest hub reading; ignore glitch readings
        }
        if (raw > 0) volts = volts == 0 ? raw : volts + VOLTAGE_SMOOTHING * (raw - volts);
        double scale = volts > 5.0 ? NOMINAL_VOLTAGE / volts : 1.0;   // above 1 on a low battery, below 1 on a full one
        double in1A  = amps(intake), in2A = amps(intake2), outA = amps(outtake) + amps(outtake2);
        double in1V  = vel(intake), in2V = vel(intake2), outV = vel(outtake);
        double rpm   = outV / TICKS_PER_MOTOR_REV * 60.0;

        // ---------------- motors: straight to full power, same command to both, no cut-off ----------------
        double p = 0;
        if (in)      p = INTAKE_POWER;
        if (reverse) p = -INTAKE_POWER;
        double fly = flywheelOn ? outtakePower : 0;
        setPower(intake, p);      // exactly 1.0 / -1.0, like V2's intake
        setPower(intake2, p);
        setPower(outtake, capped(fly, scale));
        setPower(outtake2, capped(fly, scale));

        peakIntakeA  = Math.max(peakIntakeA, in1A);
        peakIntake2A = Math.max(peakIntake2A, in2A);
        peakOuttakeA = Math.max(peakOuttakeA, outA);
        peakRpm      = Math.max(peakRpm, Math.abs(rpm));

        // ---------------- screen ----------------
        String running = in ? "Square: IN (100% power)" : reverse ? "Circle: OUT (100% power)" : "off";
        telemetry.addLine("HOLD Square=intake IN | HOLD Circle=intake OUT | R1=flywheel ON | D-pad DOWN=flywheel OFF");
        telemetry.addLine("D-pad RIGHT/LEFT=flywheel power | Options=clear peaks");
        if (!missing.isEmpty()) telemetry.addData("!! MISSING from config", missing);
        if (!note.isEmpty()) telemetry.addLine(note);
        telemetry.addLine("");
        telemetry.addData("BATTERY", "%.2f V | flywheel power x%.2f%s", volts, Math.min(scale, 1.0),
                volts < NOMINAL_VOLTAGE && volts > 0 ? "  <- BELOW 12 V: charge it, code can't add voltage" : "");
        telemetry.addData("INTAKE", running);
        telemetry.addData("  intake ", "SENT %.2f | %s | %+.0f ticks/s | %.2f A now | %.2f A peak",
                sent(intake), dirText(intake), in1V, in1A, peakIntakeA);
        telemetry.addData("  intake2", "SENT %.2f | %s | %+.0f ticks/s | %.2f A now | %.2f A peak",
                sent(intake2), dirText(intake2), in2V, in2A, peakIntake2A);
        if (intakeWanted && Math.abs(in1V) < MOVING_TICKS_S && Math.abs(in2V) < MOVING_TICKS_S && in1A > 1.0) {
            telemetry.addLine("  ROD NOT TURNING - let go (full, jammed, or a direction is wrong)");
        }
        if (intakeWanted && Math.abs(in1V) > MOVING_TICKS_S && Math.abs(in2V) > MOVING_TICKS_S) {
            telemetry.addData("  same way?", Math.signum(in1V) == Math.signum(in2V)
                    ? "YES - both encoders count the same sign"
                    : "NO - encoders count OPPOSITE signs: one encoder (or motor) is reversed");
        }
        telemetry.addLine("");
        telemetry.addData("FLYWHEEL", "%s | set %.2f, SENT %.2f | %s%s", flywheelOn ? "ON  (D-pad DOWN to stop)" : "OFF (R1 to start)",
                outtakePower, sent(outtake), dirText(outtake), outtake2 == null ? "" : " (+ outtake2)");
        telemetry.addData("  motor RPM", "%.0f now | %.0f peak   (flywheel RPM = this x chain ratio, TO MEASURE)", rpm, peakRpm);
        telemetry.addData("  amps", "%.2f A now | %.2f A peak%s", outA, peakOuttakeA, outtake2 == null ? "" : " (both motors)");
        telemetry.addData("  enc", "%d", pos(outtake));
        telemetry.addLine("");
        telemetry.addData("Directions to keep", "INTAKE_DIR=%s  INTAKE2_DIR=%s  OUTTAKE_DIR=%s",
                dirText(intake), dirText(intake2), dirText(outtake));
        telemetry.update();
    }

    @Override
    public void stop() {
        setPower(intake, 0);
        setPower(intake2, 0);
        setPower(outtake, 0);
        setPower(outtake2, 0);
    }

    // ---------------------------------------------------------------------------------------------

    private DcMotorEx motor(String name, DcMotorSimple.Direction dir, DcMotor.ZeroPowerBehavior zero, boolean required) {
        DcMotorEx m = hardwareMap.tryGet(DcMotorEx.class, name);
        if (m == null) {
            if (required) missing += (missing.isEmpty() ? "" : ", ") + name;
            return null;
        }
        m.setDirection(dir);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // plain power; the encoder still counts
        m.setZeroPowerBehavior(zero);
        m.setPower(0);
        return m;
    }

    private static void setPower(DcMotorEx m, double p) { if (m != null) m.setPower(p); }
    /** power x (12 V / battery), kept between -1 and 1: the motor never gets more than 12 V. */
    private static double capped(double power, double scale) {
        return clip(power * scale, -1.0, 1.0);
    }

    /** What the hub is actually being told to send this motor (read back from the hub). */
    private static double sent(DcMotorEx m)  { return m == null ? 0 : m.getPower(); }
    private static double amps(DcMotorEx m)  { return m == null ? 0 : m.getCurrent(CurrentUnit.AMPS); }
    private static double vel(DcMotorEx m)   { return m == null ? 0 : m.getVelocity(); }
    private static int pos(DcMotorEx m)      { return m == null ? 0 : m.getCurrentPosition(); }
    private static String dirText(DcMotorEx m) { return m == null ? "MISSING" : m.getDirection().toString(); }
    private static double clip(double v, double lo, double hi) { return Math.max(lo, Math.min(hi, v)); }

}