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
 *     HOLD Square     : intake IN             HOLD Circle     : intake OUT
 *     R1              : flywheel ON           D-pad DOWN      : flywheel OFF
 *     D-pad UP        : stopper OPEN / CLOSED (lights GREEN = open, RED = closed)
 *
 * AIM (hold Cross): the ROBOT turns to face the BLUE HIVE, like the V2 robot. The Limelight says where the
 * HIVE is; the Pinpoint's gyro turns the robot there and holds it, even if the tag flickers for a moment.
 * Let go of Cross and the right stick turns the robot again.
 *
 * SHOOT ON THE MOVE (Dec 15, still hold Cross - no new buttons): you can keep driving with the left stick while
 * aiming. A Pollen leaves the robot carrying the robot's own speed, so while moving it would land off to the side
 * (or long / short). So the robot aims at a "virtual HIVE": where the HIVE is MINUS how far the robot travels
 * while the Pollen is in the air. The Limelight finds the HIVE; the Pinpoint knows where the robot is and how fast
 * it is going (it keeps the HIVE's position even when the tag flickers), and the robot turns to lead the shot.
 * The flywheel speed comes from SHOT_TABLE for the virtual HIVE's distance (TO MEASURE - one speed until then).
 * Standing still it aims exactly like before. SHOOT_ON_THE_MOVE = false turns it all off.
 *
 * CRT - THE LIMELIGHT CORRECTS THE PINPOINT (Dec 15, still hold Cross - no new buttons): the Pinpoint tracks the
 * robot the whole match, and every new Limelight picture of the HIVE's tags corrects the Pinpoint's drift. So the
 * robot keeps knowing where BOTH CELLS are, also when no tag is in view (robot turned away, a robot in the way,
 * blurry picture): hold Cross and it still turns to the UP CELL, and the next picture fixes any drift.
 * Positions are measured from the HIVE, not from the field corner: the tags ride on the HIVE, which tips.
 * CRT_ON = false = like before (the HIVE is only remembered for HIVE_MEMORY_SEC).
 *
 * TRANSFER: both motors at full speed, BRAKE when you let go (Dec 16 - the 50% Gecko stage and the coast stop were
 * tried and taken back out). Found on the robot: "intake2" = intake + the first 2 stages, "intake" = the last stages
 * with the 2 Gecko wheels. GECKO_POWER sets the Gecko stage's speed if you want to try slowing it again.
 *
 * EXPANSION HUB MOTORS: "intake" + "intake2" (the 2 transfer motors) and "outtake" + "outtake2" (the 2 flywheel
 * motors). No turret. All 4 names must be in the robot config, spelled exactly like this.
 *
 * FLYWHEEL SPEED CONTROL (V2's flywheel PIDF, copied in): R1 spins the flywheel to SHOOT_RPM and HOLDS it there.
 * When a Pollen hits the wheel and slows it, it pushes harder (up to full power) until it is back at speed,
 * and the power is scaled by 12 V / battery so a tired battery gives the same speed as a full one.
 * SHOOT_RPM = 0 means "no speed control": both flywheel motors run at OUTTAKE_POWER (65%, battery-adjusted).
 * The Driver Hub shows the RPM and a Pollen log either way, so you can measure the right SHOOT_RPM with this TeleOp.
 *
 * !! BEFORE INIT: the robot STILL (the Pinpoint zeros at INIT).
 */
@TeleOp(name = "Biobuzzblue2players", group = "Drive")
public class Biobuzzblue2players extends OpMode {

    // ======================= HARDWARE NAMES =======================
    static final String INTAKE_NAME     = "intake";
    static final String INTAKE2_NAME    = "intake2";
    static final String OUTTAKE_NAME    = "outtake";
    static final String OUTTAKE2_NAME   = "outtake2";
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
    static final DcMotorSimple.Direction OUTTAKE2_DIR = DcMotorSimple.Direction.FORWARD;   // TO TEST: faces the other way from "outtake"

    // ======================= SERVOS & RAMP =======================
    static final int SERVO_PWM_MIN_US = 500;
    static final int SERVO_PWM_MAX_US = 2500;

    static final double ARM_LEFT_DOWN  = 0.260;   // Dec 16: was 0.240 - ramp sits a little higher off the ground
    static final double ARM_LEFT_UP    = 0.890;
    static final double ARM_RIGHT_DOWN = 0.720;   // Dec 16: was 0.740 - same 0.020, opposite way
    static final double ARM_RIGHT_UP   = 0.110;

    static final double STOPPER_CLOSED = 0.320;   // measured Dec 9 (stopper moved)
    static final double STOPPER_OPEN   = 0.110;   // measured Dec 9 (stopper moved)

    static final double RGB_RED   = 0.309;
    static final double RGB_GREEN = 0.489;

    // ======================= TRANSFER (Square in, Circle out) =======================
    // Dec 16: tested on the robot - "intake2" is the motor on the intake + first 2 stages, and "intake" is the one on
    // the last stages with the 2 Gecko wheels (the other way around from what we thought), so the powers are swapped.
    static final double INTAKE_POWER = 1.0;   // "intake2": intake + first 2 stages - full speed
    static final double GECKO_POWER  = 1.0;   // "intake": last stages + the 2 Gecko wheels - full speed (Dec 16; 0.5 was tried Dec 15)
    // BRAKE = let go of Square/Circle and the transfer stops hard, holding the Pollen (back on Dec 16). FLOAT = coasts.
    static final DcMotor.ZeroPowerBehavior TRANSFER_STOP = DcMotor.ZeroPowerBehavior.BRAKE;

    // ======================= FLYWHEEL (R1 on, D-pad DOWN off) =======================
    // TO MEASURE. This is the MOTOR's RPM (the encoder is on the motor), so the chain ratio doesn't matter here.
    // It must be BELOW the speed the wheel reaches at full power on a tired battery, or there is no extra
    // power left to win the speed back after each Pollen.
    // Dec 10: the wheel ran at 3186 RPM at 65%; in the video the Pollen that went in (2 and 3) left at ~95% of
    // the 1st one's speed -> 0.95 x 3186 = 3030. Set to 0 to go back to plain OUTTAKE_POWER (no speed control).
    static final double SHOOT_RPM = 3030;
    // Power for both flywheel motors while SHOOT_RPM = 0. It is the power at 12 V: on a fuller battery it sends a
    // bit less, on a tired one a bit more, so the wheel gets the same push all match (13 V -> 0.60, 11.5 V -> 0.68).
    static final double OUTTAKE_POWER = 0.65;          // asked for Dec 9 (full power was too fast)
    static final double TICKS_PER_REV = 28;            // goBILDA 5000-0002-4008 bare motor encoder (6000 RPM)
    static final double FLY_kV = 1.0 / 2290.0;         // F: power per tick/s at 12 V. Measured Dec 10: 65% -> 3186 RPM
    //    (= 1487 ticks/s), so 0.65 / 1487 = 1/2290 (V2 used 1/2800)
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

    // ======================= SHOOT ON THE MOVE (hold Cross while driving) =======================
    static final boolean SHOOT_ON_THE_MOVE = true;
    // TO TUNE: how long a Pollen is in the air (seconds) when shot from 50 in; it scales with distance.
    // ~0.6 s is a physics guess for this flywheel/hood. Tune it by driving SIDEWAYS past the HIVE at a steady
    // speed while shooting: Pollen land BEHIND (where the robot came from) -> make it bigger; land AHEAD -> smaller.
    static final double FLIGHT_TIME_AT_50IN = 0.6;
    // TO MEASURE: where the Limelight lens is from the robot's centre (the middle of the 4 wheels), in inches.
    static final double CAMERA_FORWARD_IN = 8.0;
    static final double CAMERA_LEFT_IN    = 0.0;
    // TO MEASURE: flywheel speed for each distance, shooting STANDING STILL. Distance = the "Shoot on move" line's
    // HIVE distance. Stand at a distance, change the RPM until all 4 go in, write both numbers here, nearest first.
    // With one row it always uses that speed (same as SHOOT_RPM, like before).
    static final double[][] SHOT_TABLE = {
            {50, SHOOT_RPM},
    };
    static final double MAX_LEAD_SPEED   = 70.0;  // robot speed (in/s) used for the lead is capped at this
    static final double AIM_KF           = 0.0033; // turn power per deg/s the aim has to keep turning while you drive

    // ======================= CRT: THE LIMELIGHT CORRECTS THE PINPOINT =======================
    static final boolean CRT_ON = true;               // false = like before: HIVE remembered for HIVE_MEMORY_SEC only
    static final double HIVE_MEMORY_SEC    = 2.0;     // (CRT_ON = false only) aims at the last known spot this long
    static final double CRT_GAIN           = 0.3;     // how much of the drift each new picture fixes (0-1; 0.3 = V5's old blend)
    static final double CRT_MAX_TURN_DEG_S = 180;     // pictures taken while turning faster than this are skipped (blur)
    static final double CRT_JUMP_IN        = 10.0;    // a picture asking for a bigger fix than this ...
    static final int    CRT_JUMP_PICTURES  = 3;       // ... must show it this many pictures in a row (e.g. robot got hit)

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
    private DcMotorEx intake, intake2, outtake, outtake2;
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
    private final double[] histX = new double[HISTORY], histY = new double[HISTORY];
    private int histIndex = 0, histCount = 0;
    private double heading = 0, yawRate = 0, lastHeading = 0, lastTime = -1;
    private boolean hasAim = false, locked = false;
    private double aimHeading = 0, aimError = 0;

    // Shoot on the move: robot position/speed (inches). raw = the Pinpoint's own (zeroed at INIT);
    // robot = raw + the Limelight's correction (CRT). The HIVE's UP CELL spot is in the same corrected frame.
    private double rawX = 0, rawY = 0, robotX = 0, robotY = 0, velX = 0, velY = 0;
    private int hiveBase = -1;
    private boolean hiveKnown = false;
    private double hiveX = 0, hiveY = 0, hiveSeenAt = -1;
    private double shotDistIn = -1, leadDeg = 0, aimRate = 0, lastAimHeading = 0, lastAimTime = -1;

    // CRT: the Pinpoint's drift as found by the Limelight, and where the 2 CELLs' tag clusters are (HIVE_CLUSTERS order)
    private double corrX = 0, corrY = 0;
    private final double[] cellX = new double[2], cellY = new double[2];
    private final boolean[] cellKnown = new boolean[2];
    private int firstCell = -1, upCell = -1;           // first CELL ever seen (it anchors the other), the UP one now
    private double lastPictureAt = -1, lastFixAt = -1, lastFixIn = 0, drivenSinceFix = 0;
    private double jumpX = 0, jumpY = 0;
    private int jumpCount = 0;
    private double targetRpm = SHOOT_RPM;
    private boolean leading = false;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // Check every name first, so ALL missing ones show at once (names are case-sensitive)
        List<String> missing = new ArrayList<>();
        for (String n : new String[]{INTAKE_NAME, INTAKE2_NAME, OUTTAKE_NAME, OUTTAKE2_NAME}) {
            if (hardwareMap.tryGet(DcMotorEx.class, n) == null) missing.add(n);
        }
        for (String n : new String[]{ARM_LEFT_NAME, ARM_RIGHT_NAME, STOPPER_NAME}) {
            if (hardwareMap.tryGet(ServoImplEx.class, n) == null) missing.add(n);
        }
        if (hardwareMap.tryGet(Limelight3A.class, LIMELIGHT_NAME) == null) missing.add(LIMELIGHT_NAME);
        if (!missing.isEmpty()) {
            throw new IllegalArgumentException("Not in the robot config (names are case-sensitive): \""
                    + String.join("\", \"", missing) + "\"");
        }

        drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);

        intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        intake.setDirection(INTAKE_DIR);
        intake.setZeroPowerBehavior(TRANSFER_STOP);

        intake2 = hardwareMap.get(DcMotorEx.class, INTAKE2_NAME);
        intake2.setDirection(INTAKE2_DIR);
        intake2.setZeroPowerBehavior(TRANSFER_STOP);

        outtake = hardwareMap.get(DcMotorEx.class, OUTTAKE_NAME);
        outtake.setDirection(OUTTAKE_DIR);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // the code below does the speed control, not the hub

        outtake2 = hardwareMap.get(DcMotorEx.class, OUTTAKE2_NAME);   // 2nd flywheel motor
        outtake2.setDirection(OUTTAKE2_DIR);
        outtake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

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
        telemetry.addLine("Biobuzzblue2players: robot STILL?");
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
        leading = false;
        targetRpm = SHOOT_RPM;
        if (gamepad1.cross) {
            double now = System.nanoTime() / 1e9;
            if (hiveSpotUsable(now)) {
                aimAtMovingShot(now);                     // aim from the (corrected) Pinpoint, leading the shot if moving
                hasAim = true;
            } else if (hiveSeen) {
                // where was the robot facing when the picture was TAKEN? aim from there
                double headingThen = headingAt(now - hiveFrameAgeMs / 1000.0);
                aimHeading = norm(headingThen - (hiveErrorDeg + AIM_OFFSET_DEG));
                aimRate = 0;
                hasAim = true;
            }
            if (hasAim) turn = aimTurnPower();
        } else {
            hasAim = false;
            locked = false;
            lastAimTime = -1;
            aimRate = 0;
        }

        drivetrain.drive(new DrivePowers(forward, strafe, turn), true);

        // ---- Intake (gamepad2: Square in, Circle out) - the Gecko stage ("intake") at GECKO_POWER ----
        if (gamepad2.square) {
            intake.setPower(GECKO_POWER);      // "intake" = the Gecko stage (Dec 16)
            intake2.setPower(INTAKE_POWER);    // "intake2" = intake + first 2 stages
        } else if (gamepad2.circle) {
            intake.setPower(-GECKO_POWER);
            intake2.setPower(-INTAKE_POWER);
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
                ? (hasAim ? String.format(Locale.US, "%s  %.1f deg off%s", locked ? "LOCKED" : "turning...", aimError,
                hiveSeen ? "" : " (no tag in view - aiming from the Pinpoint)")
                : "no BLUE HIVE tag in view")
                : "hold Cross to aim");
        telemetry.addData("Limelight sees", hiveText);
        telemetry.addData("CRT", crtText());
        telemetry.addData("Shoot on move", shootOnMoveText());
        telemetry.addData("Outtake", flywheelText());
        telemetry.addData("Pollen log", pollenLog());
        telemetry.addData("Stopper", wasStopperOpen ? "OPEN" : "CLOSED");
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
        // KF: while you drive, the aim keeps moving, so turn at that rate too; KD brakes only the difference
        double p = AIM_KP * aimError + AIM_KD * (aimRate - yawRate) + AIM_KF * aimRate;
        if (!locked) p += Math.copySign(AIM_KS, aimError);
        p *= batteryScale();
        return Math.max(-AIM_MAX_POWER, Math.min(AIM_MAX_POWER, p));
    }

    /** Pinpoint heading (+ = LEFT), turn speed, position and speed, plus a short history for the camera delay. */
    private void updateHeading() {
        pinpoint.update();
        double now = System.nanoTime() / 1e9;
        heading = Math.toDegrees(pinpoint.pose().heading());
        rawX = pinpoint.pose().x();
        rawY = pinpoint.pose().y();
        robotX = rawX + corrX;
        robotY = rawY + corrY;
        velX += 0.5 * (pinpoint.velocity().vx - velX);       // smoothed a little
        velY += 0.5 * (pinpoint.velocity().vy - velY);
        if (lastTime > 0) {
            double dt = now - lastTime;
            if (dt > 0.001 && dt < 0.2) {
                yawRate += 0.5 * (norm(heading - lastHeading) / dt - yawRate);
                drivenSinceFix += Math.hypot(velX, velY) * dt;
            }
        }
        lastHeading = heading;
        lastTime = now;
        histTime[histIndex] = now;
        histHeading[histIndex] = heading;
        histX[histIndex] = rawX;                             // the history is the Pinpoint's own, uncorrected
        histY[histIndex] = rawY;
        histIndex = (histIndex + 1) % HISTORY;
        if (histCount < HISTORY) histCount++;
    }

    private double headingAt(double time) {
        return histHeading[historyIndexAt(time)];
    }

    /** The history slot closest to `time` (or the latest one if there is no history yet). */
    private int historyIndexAt(double time) {
        if (histCount == 0) {
            histTime[0] = time;
            histHeading[0] = heading;
            histX[0] = rawX;
            histY[0] = rawY;
            return 0;
        }
        int best = (histIndex - 1 + HISTORY) % HISTORY;
        double bestDiff = Double.MAX_VALUE;
        for (int i = 0; i < histCount; i++) {
            double d = Math.abs(histTime[i] - time);
            if (d < bestDiff) { bestDiff = d; best = i; }
        }
        return best;
    }

    // ======================= SHOOT ON THE MOVE =======================

    /**
     * A Pollen keeps the robot's speed when it leaves. So aim at the HIVE minus (robot speed x time in the air):
     * that "virtual HIVE" is where the shot has to be pointed so the robot's own speed carries it onto the real one.
     * Time in the air depends on the distance, which depends on the virtual HIVE, so it is worked out 3 times.
     * Sets aimHeading, aimRate (how fast the aim is moving), leadDeg, shotDistIn and targetRpm.
     */
    private void aimAtMovingShot(double now) {
        double vx = SHOOT_ON_THE_MOVE ? velX : 0, vy = SHOOT_ON_THE_MOVE ? velY : 0;   // off: aim straight at it
        double speed = Math.hypot(vx, vy);
        if (speed > MAX_LEAD_SPEED) { vx *= MAX_LEAD_SPEED / speed; vy *= MAX_LEAD_SPEED / speed; }
        double gx = hiveX, gy = hiveY;
        for (int i = 0; i < 3; i++) {
            double d = Math.hypot(gx - robotX, gy - robotY);
            double t = FLIGHT_TIME_AT_50IN * d / 50.0;
            gx = hiveX - vx * t;
            gy = hiveY - vy * t;
        }
        double realBearing = Math.toDegrees(Math.atan2(hiveY - robotY, hiveX - robotX));
        double bearing = Math.toDegrees(Math.atan2(gy - robotY, gx - robotX));
        leadDeg = norm(bearing - realBearing);
        shotDistIn = Math.hypot(gx - robotX, gy - robotY);
        double newAim = norm(bearing - AIM_OFFSET_DEG);
        if (lastAimTime > 0 && now - lastAimTime > 0.001 && now - lastAimTime < 0.2) {
            aimRate += 0.3 * (norm(newAim - lastAimHeading) / (now - lastAimTime) - aimRate);
        } else {
            aimRate = 0;
        }
        lastAimHeading = newAim;
        lastAimTime = now;
        aimHeading = newAim;
        targetRpm = rpmFor(shotDistIn);
        leading = true;
    }

    /** Flywheel speed for a distance from SHOT_TABLE (straight line between rows, ends held flat). */
    private static double rpmFor(double distIn) {
        double[][] t = SHOT_TABLE;
        if (SHOOT_RPM <= 0 || t.length == 0) return SHOOT_RPM;
        if (distIn <= t[0][0]) return t[0][1];
        for (int i = 1; i < t.length; i++) {
            if (distIn <= t[i][0]) {
                double f = (distIn - t[i - 1][0]) / (t[i][0] - t[i - 1][0]);
                return t[i - 1][1] + f * (t[i][1] - t[i - 1][1]);
            }
        }
        return t[t.length - 1][1];
    }

    // ======================= CRT: THE LIMELIGHT CORRECTS THE PINPOINT =======================

    /**
     * Each NEW Limelight picture: where are the CELLs' tag clusters? From where the Pinpoint said the robot WAS when the
     * picture was taken (camera delay) plus where the lens sits on the robot, that is a spot on the floor in the
     * Pinpoint's frame. The CELLs don't wander, so if that spot moved, the PINPOINT drifted: the correction moves
     * CRT_GAIN of the way to fix it (one shaky picture can't jerk the aim). A fix bigger than CRT_JUMP_IN must show in
     * CRT_JUMP_PICTURES pictures in a row (e.g. the robot got hit and an odometry pod skipped) before it's used.
     * The first CELL ever seen anchors everything; when both CELLs are in one picture, the second one's spot is learned
     * from the first (same picture = no odometry in it).
     * found[i] = cluster() for HIVE_CLUSTERS[i] (null = not in this picture).
     */
    private void crtUpdate(double[][] found, double frameAgeMs) {
        if (histCount == 0) return;                                   // before START: nothing to correct yet
        double now = System.nanoTime() / 1e9;
        double takenAt = now - frameAgeMs / 1000.0;
        if (Math.abs(takenAt - lastPictureAt) < 0.002) return;        // same picture as last loop: use it once
        lastPictureAt = takenAt;
        boolean anyKnown = cellKnown[0] || cellKnown[1];
        if (anyKnown && Math.abs(yawRate) > CRT_MAX_TURN_DEG_S) return;   // spinning fast: blurry, timing too rough

        int k = historyIndexAt(takenAt);
        double h = Math.toRadians(histHeading[k]), c = Math.cos(h), s = Math.sin(h);
        double camX = histX[k] + CAMERA_FORWARD_IN * c - CAMERA_LEFT_IN * s;
        double camY = histY[k] + CAMERA_FORWARD_IN * s + CAMERA_LEFT_IN * c;
        double[] mx = new double[2], my = new double[2];             // this picture's spots, Pinpoint's own frame
        boolean[] got = new boolean[2];
        for (int i = 0; i < 2; i++) {
            double[] f = found[i];
            if (f == null || Double.isNaN(f[5])) continue;            // not seen, or angle only (no distance)
            mx[i] = camX + f[5] * c - f[6] * s;
            my[i] = camY + f[5] * s + f[6] * c;
            got[i] = true;
        }
        if (!got[0] && !got[1]) return;

        // 1) How far off is the Pinpoint? Both CELLs seen -> trust the anchor; it teaches us the other one.
        int ref = -1;
        if (got[0] && got[1] && firstCell >= 0) ref = firstCell;
        else if (got[0] && cellKnown[0]) ref = 0;
        else if (got[1] && cellKnown[1]) ref = 1;
        if (ref >= 0) {
            double wantX = cellX[ref] - mx[ref], wantY = cellY[ref] - my[ref];   // the correction this picture asks for
            double fix = Math.hypot(wantX - corrX, wantY - corrY);
            if (fix > CRT_JUMP_IN) {
                jumpCount = (jumpCount > 0 && Math.hypot(wantX - jumpX, wantY - jumpY) < CRT_JUMP_IN / 2) ? jumpCount + 1 : 1;
                jumpX = wantX;
                jumpY = wantY;
                if (jumpCount >= CRT_JUMP_PICTURES) {                 // seen again and again: it's real
                    corrX = wantX;
                    corrY = wantY;
                    jumpCount = 0;
                    noteFix(now, fix);
                }
            } else {
                jumpCount = 0;
                corrX += CRT_GAIN * (wantX - corrX);
                corrY += CRT_GAIN * (wantY - corrY);
                noteFix(now, fix * CRT_GAIN);
            }
        }
        // 2) A CELL seen for the first time gets its spot; with both in one picture, the 2nd is learned from the anchor.
        for (int i = 0; i < 2; i++) {
            if (!got[i]) continue;
            if (!cellKnown[i]) {
                cellX[i] = mx[i] + corrX;
                cellY[i] = my[i] + corrY;
                cellKnown[i] = true;
                if (firstCell < 0) firstCell = i;
                if (ref < 0) noteFix(now, 0);
            } else if (i != firstCell && got[firstCell] && ref == firstCell) {
                double wx = cellX[firstCell] + (mx[i] - mx[firstCell]), wy = cellY[firstCell] + (my[i] - my[firstCell]);
                cellX[i] += CRT_GAIN * (wx - cellX[i]);
                cellY[i] += CRT_GAIN * (wy - cellY[i]);
            }
        }
        robotX = rawX + corrX;
        robotY = rawY + corrY;
    }

    private void noteFix(double now, double inches) {
        lastFixAt = now;
        lastFixIn = inches;
        drivenSinceFix = 0;
    }

    /** Aim at the UP CELL's remembered spot? CRT on: once it's been seen. CRT off: only HIVE_MEMORY_SEC after a picture. */
    private boolean hiveSpotUsable(double now) {
        if (!hiveKnown) return false;
        if (CRT_ON) return true;
        return SHOOT_ON_THE_MOVE && now - hiveSeenAt < HIVE_MEMORY_SEC;
    }

    private String crtText() {
        if (!CRT_ON) return "off";
        if (firstCell < 0) return "waiting for the first picture of the BLUE HIVE";
        double now = System.nanoTime() / 1e9;
        return String.format(Locale.US, "last fix %.1f in, %.1f s ago (driven %.0f in since) | drift fixed %.1f in | CELLs known %d/2%s",
                lastFixIn, now - lastFixAt, drivenSinceFix, Math.hypot(corrX, corrY),
                (cellKnown[0] ? 1 : 0) + (cellKnown[1] ? 1 : 0), jumpCount > 0 ? " | BIG JUMP? checking..." : "");
    }

    private String shootOnMoveText() {
        if (!SHOOT_ON_THE_MOVE) return "off";
        double now = System.nanoTime() / 1e9;
        double speed = Math.hypot(velX, velY);
        if (!hiveSpotUsable(now)) return String.format(Locale.US, "no HIVE distance yet | moving %.0f in/s", speed);
        double dist = Math.hypot(hiveX - robotX, hiveY - robotY);
        String s = String.format(Locale.US, "HIVE %.0f in | moving %.0f in/s", dist, speed);
        if (leading) {
            boolean ready = locked && (targetRpm <= 0 || flyEncoderDead || Math.abs(targetRpm - flyRpm) < READY_RPM_TOLERANCE) && isOuttakeOn;
            s += String.format(Locale.US, " | lead %+.1f deg, shot %.0f in, %.0f RPM%s", leadDeg, shotDistIn, targetRpm, ready ? "  << SHOOT" : "");
        }
        return s;
    }

    private static double norm(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }

    // ======================= LIMELIGHT: find the BLUE HIVE =======================

    /**
     * Reads the Limelight (and lets it correct the Pinpoint), then picks the CELL to aim at: the UP one.
     * Both CELLs in view: the higher one. One in view: it is UP if it is high enough; if it reads low, the aim stays
     * on the CELL that was UP before (it never flips on one low reading). Nothing known yet: the one in view.
     */
    private void updateHive() {
        int seen = readHive();
        if (seen >= 0 && cellKnown[seen] && (hiveUpSure || upCell < 0 || !cellKnown[upCell])) upCell = seen;
        hiveKnown = upCell >= 0 && cellKnown[upCell];
        if (hiveKnown) {
            hiveX = cellX[upCell];
            hiveY = cellY[upCell];
            hiveSeenAt = lastFixAt;
        }
    }

    private boolean hiveUpSure = false;   // this picture could tell the CELL is the UP one (by height)

    /** Looks for the BLUE HIVE's tags. Prefers the upward CELL; if it can't tell, uses the nearest visible one.
     *  Returns which HIVE_CLUSTERS index it picked this loop (-1 = none). */
    private int readHive() {
        hiveSeen = false;
        hiveUpSure = false;
        LLResult result = limelight.getLatestResult();
        if (result == null) { hiveText = "no data from Limelight (not connected?)"; return -1; }
        if (result.getPipelineIndex() != APRILTAG_PIPELINE) { hiveText = "Limelight on pipeline " + result.getPipelineIndex() + ", need " + APRILTAG_PIPELINE; return -1; }
        if (result.getStaleness() > MAX_STALENESS_MS) { hiveText = "old data - camera frozen?"; return -1; }
        if (!result.isValid()) { hiveText = "no tag in view"; return -1; }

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
        if (best == null) { hiveText = "tags in view, but none of the BLUE HIVE"; return -1; }

        hiveSeen = true;
        hiveUpSure = best[3] > 0;
        hiveErrorDeg = best[0];
        hiveDistanceIn = best[1];
        hiveBase = (int) best[4];
        hiveFrameAgeMs = result.getCaptureLatency() + result.getTargetingLatency() + result.getStaleness();
        crtUpdate(found, hiveFrameAgeMs);                 // the Limelight corrects the Pinpoint (CRT)
        hiveText = String.format(Locale.US, "BLUE HIVE tags %d-%d%s %+.1f deg%s", (int) best[4], (int) best[4] + 3,
                best[3] > 0 ? " (UP cell)" : "", best[0],
                best[1] > 0 ? String.format(Locale.US, ", %.0f in away", best[1]) : "");
        return best == found[0] ? 0 : 1;
    }

    /** One 4-tag cluster: {errorDeg (+ = right, flat on the floor), distanceIn (-1 = unknown), heightIn (NaN = unknown), up, base,
     *  forward in, left in (flat on the floor, from the lens; NaN = unknown)}. */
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
        if (pts.isEmpty()) return new double[]{txSum / n, -1, Double.NaN, 0, base, Double.NaN, Double.NaN};   // angle only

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
        return new double[]{-Math.toDegrees(Math.atan2(left, fwd)), dist, CAMERA_HEIGHT_IN + up, 0, base, fwd, left};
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
            flyPower = Math.min(1.0, OUTTAKE_POWER * batteryScale());   // no speed control: 65% at 12 V
        } else {
            double targetTps = targetRpm / 60.0 * TICKS_PER_REV;      // SHOOT_RPM, or SHOT_TABLE's while aiming on the move
            double error = targetTps - tps;
            boolean near = Math.abs(targetRpm - flyRpm) < READY_RPM_TOLERANCE;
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
            // Then it falls back to OUTTAKE_POWER (so you can still shoot) and says so on the screen.
            if (flyPower > 0.5 && flyRpm < 200) {
                if (flyDeadSince < 0) flyDeadSince = now;
                else if (now - flyDeadSince > 1.0) flyEncoderDead = true;
            } else {
                flyDeadSince = -1;
            }
        }
        outtake.setPower(flyPower);
        outtake2.setPower(flyPower);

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
        if (flyEncoderDead) return String.format(Locale.US, "%.0f%% POWER - outtake encoder reads 0, check its cable (%.0f RPM)", OUTTAKE_POWER * 100, flyRpm);
        if (SHOOT_RPM <= 0) return String.format(Locale.US, "%.0f%% POWER (sending %.2f), no speed control | %.0f RPM", OUTTAKE_POWER * 100, flyPower, flyRpm);
        return String.format(Locale.US, "%.0f / %.0f RPM %s | power %.2f", flyRpm, targetRpm,
                Math.abs(targetRpm - flyRpm) < READY_RPM_TOLERANCE ? "AT SPEED" : (flySatHigh ? "catching up (full power)" : "..."), flyPower);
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