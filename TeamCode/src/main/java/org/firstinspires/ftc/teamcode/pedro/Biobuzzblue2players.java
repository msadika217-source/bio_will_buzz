package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * Biobuzzblue2players (V5) - TWO players: user 1 drives / ramp / aims, user 2 runs intake / stopper / outtake.
 * Aims at the BLUE HIVE only (AprilTags 38-45). Everything this TeleOp needs is in this one file
 * (plus Constants.java for the drive motors and the Pinpoint).
 *
 * CONTROLS (two players):
 *   USER 1 (gamepad 1) - driving, Flower ramp, aiming:
 *     Left stick      : drive / strafe        Right stick L/R : turn
 *     HOLD Cross      : aim the ROBOT at the BLUE HIVE
 *     R2 / L2         : Flower ramp DOWN / UP
 *   USER 2 (gamepad 2) - intake, stopper, outtake (same buttons as the one-player TeleOp):
 *     HOLD Square     : intake IN 100%        HOLD Circle     : intake OUT 100%
 *     R1              : flywheel ON           D-pad DOWN      : flywheel OFF
 *     D-pad UP        : stopper OPEN / CLOSED (lights GREEN = open, RED = closed)
 *
 * AIM (hold Cross): the ROBOT turns to face the BLUE HIVE, like the V2 robot. The Limelight says where the
 * HIVE is; the Pinpoint's gyro turns the robot there and holds it, even if the tag flickers for a moment.
 * Let go of Cross and the right stick turns the robot again.
 *
 * TURRET: no longer turns. It is held at CENTER (the outtake facing the flower intake ramp).
 *
 * FLYWHEEL SPEED CONTROL (V2's flywheel PIDF, copied in): R1 spins the flywheel to SHOOT_RPM and HOLDS it there.
 * When a Pollen hits the wheel and slows it, it pushes harder (up to full power) until it is back at speed,
 * and the power is scaled by 12 V / battery so a tired battery gives the same speed as a full one.
 * SHOOT_RPM = 0 means "no speed control, plain full power" (how it was before). The Driver Hub shows the RPM and a
 * Pollen log either way, so you can measure the right SHOOT_RPM with this same TeleOp.
 *
 * !! BEFORE INIT: turret at CENTER and the robot STILL (the turret encoder and the Pinpoint zero at INIT).
 */
@TeleOp(name = "Biobuzzblue2players", group = "Drive")
public class Biobuzzblue2players extends OpMode {

    // ======================= HARDWARE NAMES =======================
    static final String INTAKE_NAME     = "intake";
    static final String INTAKE2_NAME    = "intake2";
    static final String OUTTAKE_NAME    = "outtake";
    static final String OUTTAKE2_NAME   = "outtake2";
    static final String TURRET_NAME     = "turret";
    static final String LIMELIGHT_NAME  = "limelight";
    static final String ARM_LEFT_NAME   = "AxonLeft";
    static final String ARM_RIGHT_NAME  = "AxonRight";
    static final String STOPPER_NAME    = "stopper";
    static final String RGB_LIGHT_NAME  = "rgbLight";
    static final String RGB_LIGHT2_NAME = "rgblight2";

    // ======================= DIRECTIONS =======================
    static final DcMotorSimple.Direction INTAKE_DIR   = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction INTAKE2_DIR  = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction OUTTAKE_DIR  = DcMotorSimple.Direction.REVERSE;
    static final DcMotorSimple.Direction OUTTAKE2_DIR = DcMotorSimple.Direction.FORWARD;
    static final DcMotorSimple.Direction TURRET_DIR   = DcMotorSimple.Direction.FORWARD;

    // ======================= SERVOS & RAMP =======================
    static final int SERVO_PWM_MIN_US = 500;
    static final int SERVO_PWM_MAX_US = 2500;

    static final double ARM_LEFT_DOWN  = 0.240;
    static final double ARM_LEFT_UP    = 0.890;
    static final double ARM_RIGHT_DOWN = 0.740;
    static final double ARM_RIGHT_UP   = 0.110;

    static final double STOPPER_CLOSED = 0.630;
    static final double STOPPER_OPEN   = 0.370;

    static final double RGB_RED   = 0.309;
    static final double RGB_GREEN = 0.489;

    // ======================= TURRET (held at CENTER) =======================
    static final double TURRET_TICKS_PER_DEG = 6.306;   // measured Dec 5
    static final double TURRET_HOLD_KP       = 0.02;    // power per degree off CENTER
    static final double TURRET_HOLD_KS       = 0.06;    // small push to beat friction
    static final double TURRET_HOLD_MAX      = 0.30;
    static final double TURRET_HOLD_DEADBAND = 1.5;     // degrees: closer than this = leave it

    // ======================= FLYWHEEL (R1 on, D-pad DOWN off) =======================
    // TO MEASURE. This is the MOTOR's RPM (the encoder is on the motor), so the chain ratio doesn't matter here.
    // It must be BELOW the speed the wheel reaches at full power on a tired battery, or there is no extra
    // power left to win the speed back after each Pollen.
    static final double SHOOT_RPM = 0;                 // 0 = plain full power, no speed control (old behaviour)
    static final double TICKS_PER_REV = 28;            // goBILDA 5000-0002-4008 bare motor encoder (6000 RPM)
    static final double FLY_kV = 1.0 / 2800.0;         // F: power per tick/s at 12 V (6000 RPM = 2800 ticks/s)
    static final double FLY_kS = 0.0;                  // F: extra power to overcome friction
    static final double FLY_kP = 0.004;                // P: push back when a Pollen slows the wheel (V2)
    static final double FLY_kI = 0.012;                // I: learns the leftover power it needs to hold speed (V2)
    static final double FLY_I_ZONE_RPM = 300;          // I only works within this many RPM of the target
    static final double FLY_I_RATE_RPM = 40;           // I treats any bigger error as this much
    static final double FLY_I_WAIT_SEC = 0.8;          // I pauses this long after a Pollen knocks the speed down
    static final double FLY_I_MAX      = 0.30;         // I adds at most this much power
    static final double READY_RPM_TOLERANCE = 60;      // "AT SPEED" within this many RPM
    static final double POLLEN_DROP_RPM = 60;          // Pollen log: a sudden drop this big = a Pollen went through
    static final double POLLEN_RISE_RPM = 30;          // Pollen log: climbing back this much = ready for the next one

    // ======================= AIM (hold Cross) =======================
    // Gains start from V2's gyro aim (tuned Oct 17). + turn = LEFT.
    static final double AIM_KP         = 0.021;   // turn power per degree off target
    static final double AIM_KD         = 0.0016;  // braking per degree/second of turning (stops wobble)
    static final double AIM_KS         = 0.05;    // minimum push to overcome friction
    static final double AIM_MAX_POWER  = 0.60;    // fastest it turns while aiming
    static final double AIM_TOLERANCE  = 1.5;     // "LOCKED" within this many degrees
    static final double AIM_OFFSET_DEG = 0.0;     // + if shots land LEFT, - if they land RIGHT

    // ======================= LIMELIGHT / HIVE =======================
    // BLUE HIVE: two CELLS, a 4-tag cluster under each (tags 38-45). Only the upward CELL scores;
    // its tags are about 15 in higher than the downward CELL's.
    static final int[] HIVE_CLUSTERS = {38, 42};
    static final double CAMERA_HEIGHT_IN = 9.06;   // CAD R69: lens height
    static final double CAMERA_PITCH_DEG = 42.0;   // CAD R69: tilted up
    static final double UP_CELL_MIN_HEIGHT_IN = 41.0;
    static final int APRILTAG_PIPELINE = 0;
    static final long MAX_STALENESS_MS = 150;
    static final double METERS_TO_INCHES = 39.3701;
    static final double[] TAG_OFFSETS_IN = {-6.50, -2.75, 2.75, 6.50};
    // ========================================================

    private Mecanum drivetrain;
    private DcMotorEx intake, intake2, outtake, outtake2, turret;
    private ServoImplEx armLeft, armRight, stopper;
    private Servo rgbLight, rgbLight2;
    private Limelight3A limelight;
    private PinpointLocalizer pinpoint;

    private double armTargetTravel = 1.0;   // starts UP
    private boolean wasStopperOpen = false;
    private boolean prevDpadUp = false;
    private boolean isOuttakeOn = false;
    private double volts = 0;

    // Flywheel
    private double flyRpm = 0, flyPower = 0, flyIntegral = 0, flyLastTime = -1, flyNearSince = 0, flyDeadSince = -1;
    private boolean flySatHigh = false, flySatLow = false, flyEncoderDead = false, flyWasOn = false;
    // Pollen log (V2's ball log): speed when each Pollen hit, how far it knocked the wheel down, time since the last one
    private final double[] hitBefore = new double[8], hitLow = new double[8], hitGap = new double[8];
    private int hitCount = 0, currentHit = -1;
    private boolean flyReached = false, flyArmed = false;
    private double flySmoothRpm = 0, flySteadySince = 0, flyBaseRpm = 0, flyLowRpm = 0, flySagSince = 0, flyLastHit = 0;

    // Limelight result (this loop)
    private boolean hiveSeen = false;
    private double hiveErrorDeg = 0;     // + = HIVE is RIGHT of straight ahead
    private double hiveDistanceIn = -1;
    private double hiveFrameAgeMs = 0;
    private String hiveText = "nothing";

    // Aim
    private static final int HISTORY = 128;
    private final double[] histTime = new double[HISTORY], histHeading = new double[HISTORY];
    private int histIndex = 0, histCount = 0;
    private double heading = 0, yawRate = 0, lastHeading = 0, lastTime = -1;
    private boolean hasAim = false, locked = false;
    private double aimHeading = 0, aimError = 0;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);

        intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        intake.setDirection(INTAKE_DIR);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake2 = hardwareMap.get(DcMotorEx.class, INTAKE2_NAME);
        intake2.setDirection(INTAKE2_DIR);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        outtake = hardwareMap.get(DcMotorEx.class, OUTTAKE_NAME);
        outtake.setDirection(OUTTAKE_DIR);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // the code below does the speed control, not the hub

        outtake2 = hardwareMap.tryGet(DcMotorEx.class, OUTTAKE2_NAME);
        if (outtake2 != null) {
            outtake2.setDirection(OUTTAKE2_DIR);
            outtake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            outtake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        turret = hardwareMap.get(DcMotorEx.class, TURRET_NAME);
        turret.setDirection(TURRET_DIR);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);   // 0 = CENTER: turret must be at CENTER now
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        armLeft = hardwareMap.get(ServoImplEx.class, ARM_LEFT_NAME);
        armLeft.setPwmRange(new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US));
        armRight = hardwareMap.get(ServoImplEx.class, ARM_RIGHT_NAME);
        armRight.setPwmRange(new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US));
        stopper = hardwareMap.get(ServoImplEx.class, STOPPER_NAME);
        stopper.setPwmRange(new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US));

        rgbLight = hardwareMap.tryGet(Servo.class, RGB_LIGHT_NAME);
        rgbLight2 = hardwareMap.tryGet(Servo.class, RGB_LIGHT2_NAME);

        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        pinpoint = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);   // robot must be STILL now
        pinpoint.setPose(Pose.zero());

        telemetry.setMsTransmissionInterval(50);
    }

    @Override
    public void init_loop() {
        updateBattery();
        updateHive();
        telemetry.addLine("Biobuzzblue2players: turret at CENTER and robot STILL?");
        telemetry.addData("Limelight sees", hiveText);
        telemetry.addData("Battery", String.format(Locale.US, "%.2f V", volts));
        telemetry.update();
    }

    @Override
    public void start() {
        stopper.setPosition(STOPPER_CLOSED);
        setRamp(armTargetTravel);
        isOuttakeOn = false;
        if (rgbLight != null) rgbLight.setPosition(RGB_RED);
        if (rgbLight2 != null) rgbLight2.setPosition(RGB_RED);
    }

    @Override
    public void loop() {
        updateBattery();
        updateHeading();
        updateHive();

        // ---- Driving (gamepad1) ----
        double forward = -gamepad1.left_stick_y;
        double strafe  = -gamepad1.left_stick_x;
        double turn    = -gamepad1.right_stick_x;

        // ---- Aim the robot at the BLUE HIVE (gamepad1 holds Cross) ----
        if (gamepad1.cross) {
            if (hiveSeen) {
                // where was the robot facing when the picture was TAKEN? aim from there
                double headingThen = headingAt(System.nanoTime() / 1e9 - hiveFrameAgeMs / 1000.0);
                aimHeading = norm(headingThen - (hiveErrorDeg + AIM_OFFSET_DEG));
                hasAim = true;
            }
            if (hasAim) turn = aimTurnPower();
        } else {
            hasAim = false;
            locked = false;
        }

        drivetrain.drive(new DrivePowers(forward, strafe, turn), true);

        // ---- Turret: held at CENTER ----
        double turretDeg = turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
        double turretPower = 0;
        if (Math.abs(turretDeg) > TURRET_HOLD_DEADBAND) {
            turretPower = -(TURRET_HOLD_KP * turretDeg + Math.copySign(TURRET_HOLD_KS, turretDeg));
            turretPower = Math.max(-TURRET_HOLD_MAX, Math.min(TURRET_HOLD_MAX, turretPower));
        }
        turret.setPower(turretPower);

        // ---- Intake (gamepad2: Square in, Circle out) ----
        if (gamepad2.square) {
            intake.setPower(1.0);
            intake2.setPower(1.0);
        } else if (gamepad2.circle) {
            intake.setPower(-1.0);
            intake2.setPower(-1.0);
        } else {
            intake.setPower(0.0);
            intake2.setPower(0.0);
        }

        // ---- Outtake (gamepad2: R1 ON, D-pad DOWN OFF) ----
        if (gamepad2.right_bumper) {
            isOuttakeOn = true;
        } else if (gamepad2.dpad_down) {
            isOuttakeOn = false;
        }
        updateFlywheel(isOuttakeOn);

        // ---- Flower ramp (gamepad1: R2 DOWN, L2 UP) ----
        if (gamepad1.right_trigger > 0.5) {
            armTargetTravel = 0.0;
        } else if (gamepad1.left_trigger > 0.5) {
            armTargetTravel = 1.0;
        }
        setRamp(armTargetTravel);

        // ---- Stopper (gamepad2: D-pad UP toggles) ----
        if (gamepad2.dpad_up && !prevDpadUp) {
            wasStopperOpen = !wasStopperOpen;
            stopper.setPosition(wasStopperOpen ? STOPPER_OPEN : STOPPER_CLOSED);
            if (wasStopperOpen) resetPollenLog();          // each volley starts a fresh Pollen log
        }
        prevDpadUp = gamepad2.dpad_up;

        // ---- Lights: GREEN = stopper open, RED = closed ----
        if (rgbLight != null) rgbLight.setPosition(wasStopperOpen ? RGB_GREEN : RGB_RED);
        if (rgbLight2 != null) rgbLight2.setPosition(wasStopperOpen ? RGB_GREEN : RGB_RED);

        // ---- Telemetry ----
        telemetry.addData("Aim (BLUE)", gamepad1.cross
                ? (hasAim ? String.format(Locale.US, "%s  %.1f deg off", locked ? "LOCKED" : "turning...", aimError)
                : "no BLUE HIVE tag in view")
                : "hold Cross to aim");
        telemetry.addData("Limelight sees", hiveText);
        telemetry.addData("Outtake", flywheelText());
        telemetry.addData("Pollen log", pollenLog());
        telemetry.addData("Stopper", wasStopperOpen ? "OPEN" : "CLOSED");
        telemetry.addData("Turret", String.format(Locale.US, "held at CENTER (%+.0f deg)", turretDeg));
        telemetry.addData("Battery", String.format(Locale.US, "%.2f V %s", volts, volts < 12.0 ? " <- LOW, CHARGE" : ""));
        telemetry.update();
    }

    @Override
    public void stop() {
        if (limelight != null) limelight.stop();
    }

    // ======================= AIM =======================

    /** Turn power toward aimHeading (+ = turn LEFT), battery-compensated (same idea as the V2 robot's aim). */
    private double aimTurnPower() {
        aimError = norm(aimHeading - heading);
        if (locked && Math.abs(aimError) > 2 * AIM_TOLERANCE) locked = false;
        if (!locked && Math.abs(aimError) < AIM_TOLERANCE && Math.abs(yawRate) < 20) locked = true;
        double p = AIM_KP * aimError - AIM_KD * yawRate;
        if (!locked) p += Math.copySign(AIM_KS, aimError);
        p *= batteryScale();
        return Math.max(-AIM_MAX_POWER, Math.min(AIM_MAX_POWER, p));
    }

    /** Pinpoint gyro heading (+ = LEFT) and turn speed, plus a short history for the camera delay. */
    private void updateHeading() {
        pinpoint.update();
        double now = System.nanoTime() / 1e9;
        heading = Math.toDegrees(pinpoint.pose().heading());
        if (lastTime > 0) {
            double dt = now - lastTime;
            if (dt > 0.001 && dt < 0.2) yawRate += 0.5 * (norm(heading - lastHeading) / dt - yawRate);
        }
        lastHeading = heading;
        lastTime = now;
        histTime[histIndex] = now;
        histHeading[histIndex] = heading;
        histIndex = (histIndex + 1) % HISTORY;
        if (histCount < HISTORY) histCount++;
    }

    private double headingAt(double time) {
        double best = heading, bestDiff = Double.MAX_VALUE;
        for (int i = 0; i < histCount; i++) {
            double d = Math.abs(histTime[i] - time);
            if (d < bestDiff) { bestDiff = d; best = histHeading[i]; }
        }
        return best;
    }

    private static double norm(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }

    // ======================= LIMELIGHT: find the BLUE HIVE =======================

    /** Looks for the BLUE HIVE's tags. Prefers the upward CELL; if it can't tell, uses the nearest visible one. */
    private void updateHive() {
        hiveSeen = false;
        LLResult result = limelight.getLatestResult();
        if (result == null) { hiveText = "no data from Limelight (not connected?)"; return; }
        if (result.getPipelineIndex() != APRILTAG_PIPELINE) { hiveText = "Limelight on pipeline " + result.getPipelineIndex() + ", need " + APRILTAG_PIPELINE; return; }
        if (result.getStaleness() > MAX_STALENESS_MS) { hiveText = "old data - camera frozen?"; return; }
        if (!result.isValid()) { hiveText = "no tag in view"; return; }

        List<LLResultTypes.FiducialResult> all = result.getFiducialResults();
        double[] best = null;    // {errorDeg, distanceIn, heightIn, up(1/0), base}
        double[][] found = new double[HIVE_CLUSTERS.length][];
        for (int k = 0; k < HIVE_CLUSTERS.length; k++) found[k] = cluster(HIVE_CLUSTERS[k], all);
        if (found[0] != null && found[1] != null && !Double.isNaN(found[0][2]) && !Double.isNaN(found[1][2])) {
            best = found[0][2] >= found[1][2] ? found[0] : found[1];      // both seen: the higher one is UP
            best[3] = 1;
        } else {
            for (double[] c : found) {
                if (c == null) continue;
                c[3] = (!Double.isNaN(c[2]) && c[2] >= UP_CELL_MIN_HEIGHT_IN) ? 1 : 0;
                if (best == null || c[3] > best[3] || (c[3] == best[3] && c[1] > 0 && (best[1] < 0 || c[1] < best[1]))) best = c;
            }
        }
        if (best == null) { hiveText = "tags in view, but none of the BLUE HIVE"; return; }

        hiveSeen = true;
        hiveErrorDeg = best[0];
        hiveDistanceIn = best[1];
        hiveFrameAgeMs = result.getCaptureLatency() + result.getTargetingLatency() + result.getStaleness();
        hiveText = String.format(Locale.US, "BLUE HIVE tags %d-%d%s %+.1f deg%s", (int) best[4], (int) best[4] + 3,
                best[3] > 0 ? " (UP cell)" : "", best[0],
                best[1] > 0 ? String.format(Locale.US, ", %.0f in away", best[1]) : "");
    }

    /** One 4-tag cluster: {errorDeg (+ = right, flat on the floor), distanceIn (-1 = unknown), heightIn (NaN = unknown), up, base}. */
    private double[] cluster(int base, List<LLResultTypes.FiducialResult> all) {
        List<double[]> pts = new ArrayList<>();
        List<Double> offs = new ArrayList<>();
        double txSum = 0;
        int n = 0;
        for (LLResultTypes.FiducialResult t : all) {
            int id = t.getFiducialId();
            if (id < base || id >= base + 4) continue;
            n++;
            txSum += t.getTargetXDegrees();
            Pose3D pose = t.getTargetPoseCameraSpace();
            if (pose == null) continue;
            Position p = pose.getPosition();
            if (p.x == 0 && p.y == 0 && p.z == 0) continue;            // no 3D for this tag
            pts.add(new double[]{p.x * METERS_TO_INCHES, p.y * METERS_TO_INCHES, p.z * METERS_TO_INCHES});
            offs.add(TAG_OFFSETS_IN[id - base]);
        }
        if (n == 0) return null;
        if (pts.isEmpty()) return new double[]{txSum / n, -1, Double.NaN, 0, base};   // angle only

        // centre of the whole cluster, so the aim doesn't shift when only some tags show
        double[] c;
        if (pts.size() >= 2) {
            int ia = 0, ib = 0;
            for (int i = 0; i < offs.size(); i++) {
                if (offs.get(i) < offs.get(ia)) ia = i;
                if (offs.get(i) > offs.get(ib)) ib = i;
            }
            double span = offs.get(ib) - offs.get(ia);
            double[] pa = pts.get(ia), pb = pts.get(ib);
            double oa = offs.get(ia);
            c = new double[]{pa[0] - oa * (pb[0] - pa[0]) / span, pa[1] - oa * (pb[1] - pa[1]) / span, pa[2] - oa * (pb[2] - pa[2]) / span};
        } else {
            c = pts.get(0);
        }
        // undo the camera's upward tilt (camera space: x right, y down, z out of the lens)
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        double fwd  = c[1] * Math.sin(pitch) + c[2] * Math.cos(pitch);
        double left = -c[0];
        double up   = -c[1] * Math.cos(pitch) + c[2] * Math.sin(pitch);
        double dist = Math.sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
        return new double[]{-Math.toDegrees(Math.atan2(left, fwd)), dist, CAMERA_HEIGHT_IN + up, 0, base};
    }

    // ======================= FLYWHEEL SPEED CONTROL =======================

    /**
     * Holds the flywheel at SHOOT_RPM (V2's Flywheel PIDF): power = (feedforward + P + I) x 12 V / battery.
     * A Pollen slowing the wheel -> P pushes harder at once (full power about 200 RPM low), then eases off as
     * the wheel comes back. I slowly learns the power it really needs, and pauses right after a Pollen hit.
     */
    private void updateFlywheel(boolean on) {
        double now = System.nanoTime() / 1e9;
        double dt = flyLastTime > 0 ? Math.min(now - flyLastTime, 0.1) : 0;
        flyLastTime = now;
        double tps = Math.abs(outtake.getVelocity());            // the wheel only spins one way
        flyRpm = tps / TICKS_PER_REV * 60.0;
        if (on && !flyWasOn) {                                   // R1 just pressed: fresh Pollen log
            resetPollenLog();
            flyReached = false;
            flySteadySince = now;
        }
        flyWasOn = on;

        if (!on) {
            flyPower = 0;
            flySatHigh = flySatLow = false;
            flyDeadSince = -1;
            flyEncoderDead = false;                              // checked again on the next spin-up
            // flyIntegral is KEPT, so the next spin-up lands on the right speed straight away
        } else if (SHOOT_RPM <= 0 || flyEncoderDead) {
            flyPower = 1.0;                                      // no speed control: plain full power
        } else {
            double targetTps = SHOOT_RPM / 60.0 * TICKS_PER_REV;
            double error = targetTps - tps;
            boolean near = Math.abs(SHOOT_RPM - flyRpm) < READY_RPM_TOLERANCE;
            if (near) flyNearSince = now;
            boolean justKnocked = !near && (now - flyNearSince) < FLY_I_WAIT_SEC;   // a Pollen just hit
            boolean pinned = (flySatHigh && error > 0) || (flySatLow && error < 0);
            double iZone = FLY_I_ZONE_RPM / 60.0 * TICKS_PER_REV, iRate = FLY_I_RATE_RPM / 60.0 * TICKS_PER_REV;
            if (!pinned && !justKnocked && Math.abs(error) < iZone) {
                flyIntegral += Math.max(-iRate, Math.min(iRate, error)) * dt;
            }
            double iMax = FLY_I_MAX / FLY_kI;
            flyIntegral = Math.max(-iMax, Math.min(iMax, flyIntegral));

            double power12 = FLY_kV * targetTps + FLY_kS + FLY_kP * error + FLY_kI * flyIntegral;   // power at 12 V
            double p = power12 * batteryScale();
            flySatHigh = p >= 1.0;
            flySatLow = p <= 0.0;
            flyPower = Math.max(0.0, Math.min(1.0, p));

            // Encoder check: lots of power but the encoder says the wheel isn't turning -> cable out.
            // Then it falls back to plain full power (so you can still shoot) and says so on the screen.
            if (flyPower > 0.5 && flyRpm < 200) {
                if (flyDeadSince < 0) flyDeadSince = now;
                else if (now - flyDeadSince > 1.0) flyEncoderDead = true;
            } else {
                flyDeadSince = -1;
            }
        }
        outtake.setPower(flyPower);
        if (outtake2 != null) outtake2.setPower(flyPower);

        // Pollen log: starts once the wheel has held a steady speed for 0.25 s, so spin-up never counts as a Pollen.
        if (on && !flyEncoderDead) {
            flySmoothRpm += (1 - Math.exp(-dt / 0.15)) * (flyRpm - flySmoothRpm);
            if (!flyReached) {
                if (flyRpm < 300 || Math.abs(flyRpm - flySmoothRpm) > 40) flySteadySince = now;
                if (now - flySteadySince >= 0.25) {
                    flyReached = true;
                    flyArmed = true;
                    flyBaseRpm = flyLowRpm = flyRpm;
                    flySagSince = now;
                }
            } else {
                logPollen(dt, now);
            }
        }
    }

    /** V2's ball log: each sudden drop = one Pollen. Remembers the speed it hit at and how far it knocked the wheel down. */
    private void logPollen(double dt, double now) {
        if (flyArmed) {
            double diff = flyRpm - flyBaseRpm;
            if (diff < -POLLEN_DROP_RPM) {                               // a Pollen just hit the wheel
                if (hitCount < hitBefore.length) {
                    hitBefore[hitCount] = flyBaseRpm;
                    hitLow[hitCount] = flyRpm;
                    hitGap[hitCount] = hitCount == 0 ? 0 : now - flyLastHit;
                    currentHit = hitCount++;
                } else {
                    currentHit = -1;
                }
                flyLastHit = now;
                flyLowRpm = flyRpm;
                flyArmed = false;
            } else if (diff > 35) {                                      // climbing: keep up with it
                flyBaseRpm += (1 - Math.exp(-dt / 0.04)) * diff;
                flySagSince = now;
            } else if (diff >= -35) {                                    // normal encoder noise: smooth it out
                flyBaseRpm += (1 - Math.exp(-dt / 0.15)) * diff;
                flySagSince = now;
            } else if (now - flySagSince > 0.4) {                        // sat lower for a while: not a Pollen
                flyBaseRpm = flyRpm;
                flySagSince = now;
            }                                                            // else: maybe a Pollen starting - hold still
        } else {
            flyLowRpm = Math.min(flyLowRpm, flyRpm);
            if (currentHit >= 0) hitLow[currentHit] = flyLowRpm;
            if (flyRpm > flyLowRpm + POLLEN_RISE_RPM) {                  // coming back up: ready for the next one
                flyArmed = true;
                flyBaseRpm = flyRpm;
                currentHit = -1;
                flySagSince = now;
            }
        }
    }

    private void resetPollenLog() {
        hitCount = 0;
        currentHit = -1;
        flyArmed = true;
        flyBaseRpm = flyLowRpm = flyRpm;
        flySagSince = System.nanoTime() / 1e9;
    }

    /** e.g. "1) 4200 (-310)  2) 4190 (-330, +0.42s)". ONE entry with a huge drop = several Pollen too close together. */
    private String pollenLog() {
        if (hitCount == 0) return "no Pollen yet (clears on R1 and when the stopper opens)";
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < hitCount; i++) {
            sb.append(i + 1).append(") ").append(Math.round(hitBefore[i])).append(" (-").append(Math.round(hitBefore[i] - hitLow[i]));
            if (i > 0) sb.append(String.format(Locale.US, ", +%.2fs", hitGap[i]));
            sb.append(")  ");
        }
        return sb.toString().trim();
    }

    private String flywheelText() {
        if (flyPower == 0 && !isOuttakeOn) return "OFF (R1 to start)";
        if (flyEncoderDead) return String.format(Locale.US, "FULL POWER - outtake encoder reads 0, check its cable (%.0f RPM)", flyRpm);
        if (SHOOT_RPM <= 0) return String.format(Locale.US, "FULL POWER, no speed control (%.0f RPM)", flyRpm);
        return String.format(Locale.US, "%.0f / %.0f RPM %s | power %.2f", flyRpm, SHOOT_RPM,
                Math.abs(SHOOT_RPM - flyRpm) < READY_RPM_TOLERANCE ? "AT SPEED" : (flySatHigh ? "catching up (full power)" : "..."), flyPower);
    }

    // ======================= HELPERS =======================

    private void updateBattery() {
        double raw = 0;
        for (VoltageSensor v : hardwareMap.getAll(VoltageSensor.class)) {
            double x = v.getVoltage();
            if (x > 5.0 && (raw == 0 || x < raw)) raw = x;
        }
        if (raw > 0) volts = volts == 0 ? raw : volts + 0.2 * (raw - volts);
    }

    /** 12 V / battery: makes the aim and the flywheel act the same on a full or a tired battery. */
    private double batteryScale() {
        return 12.0 / Math.max(volts, 9.0);
    }

    /** Moves the mirrored ramp servos together: 0 = DOWN, 1 = UP. */
    private void setRamp(double travel) {
        travel = Math.max(0.0, Math.min(1.0, travel));
        if (armLeft != null) armLeft.setPosition(ARM_LEFT_DOWN + travel * (ARM_LEFT_UP - ARM_LEFT_DOWN));
        if (armRight != null) armRight.setPosition(ARM_RIGHT_DOWN + travel * (ARM_RIGHT_UP - ARM_RIGHT_DOWN));
    }
}