package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/*
 * North Blue - South Red turned half a turn around the middle of the field (Dec 11). Every position is
 * 141.5 minus the South Red one and every heading is the South Red one + 180 (same as Zack's Nov 14 blue autos).
 * Same robot code, same timing, same numbers to tune. NO LIMELIGHT: the Pinpoint (odoPods) does all the aiming.
 *
 * WHAT IT DOES
 *   1. Back on the REAR wall (far from the audience), straight behind the BLUE HIVE: shoots the 4 preloads into
 *      the rear-side CELL (the one that starts UP for blue) = TIP 1. The AUDIENCE-side cell comes up.
 *   2. FLOWER on the BLUE (side) wall, right next to the start: creeps in, takes its Pollen.
 *   3. Down the blue side, round the HIVE, backs onto the AUDIENCE wall straight behind the HIVE, shoots them.
 *   4. Turns round to the FLOWER on the AUDIENCE wall, in front of the HIVE (right next to that spot), takes
 *      its Pollen, turns back round, backs onto the same spot, shoots them.                 (8 in = TIP 2)
 *   (Order changed Dec 11: side FLOWER first, then the one in front of the HIVE.)
 *   5. PARKS in the blue LOADING ZONE (against the blue wall, 2nd tile from the audience wall), clear of the wall.
 *   At LEAVE_AT_SEC, if it is still touching a wall, it shoots whatever it has and steps 3 in off the wall
 *   (LEAVE = "no longer contacting the perimeter wall").
 *
 * WHEN IT SHOOTS: never before the flywheel has been spinning for FLYWHEEL_SETTLE_SEC (3 s), and only once it is
 *   at speed and square on the wall. For the preloads that means a 3 s wait at the start. For the 2 FLOWER
 *   volleys (tip 2) the flywheel is started early - the moment it docks on the FLOWER - so by the time it is
 *   back on the wall the 3 s are long over and it shoots straight away.
 *
 * HOW IT AIMS WITHOUT THE CAMERA
 *   Both shooting spots are straight behind the HIVE with the robot's BACK FLAT ON THE WALL, so facing the
 *   HIVE = facing straight out from the wall (270 at the start, 90 on the audience wall). The Pinpoint holds
 *   that heading and a light backwards push keeps the back on the wall while it shoots.
 *   Both spots are the same distance from their CELL (~49 in), so ONE flywheel speed works for every volley.
 *
 * HOW IT TAKES POLLEN (Zack's Nov 13 creep from ZackAuto, plus the Dec 11 rocking)
 *   Drives to a spot in front of it, facing it, ramp DOWN -> creeps in at low power until the robot stops
 *   against it -> ROCKS: backs off ~2 in, pushes back in, SHAKE_TIMES times, so the Pollen go in
 *   -> a short final push -> drives back to the wall.
 *   The intake + transfer then KEEP RUNNING all the way back to the wall and until the volley is fired,
 *   so no Pollen can roll back out.
 *
 * Copied from South Red: hardware names, directions, ramp + stopper numbers, the flywheel speed control
 * (battery-adjusted, both motors) and the Pollen log. If you change a number in one, change it in the other.
 *
 * FIELD (Pedro inches): (0,0) = RED / audience corner, x = inches from the RED wall, y = inches from the
 * AUDIENCE wall. Floor = 141.5 in wall to wall. Heading 0 = facing the BLUE wall, 90 = facing away from the
 * audience, 270 = facing the audience.
 *
 * !! START: BACK FLAT on the REAR wall, outtake facing the HIVE, robot CENTRED on the tile in front of
 * !!        the BLUE HIVE (the blue-side tile that touches the centre seam): same gap from each side of the
 * !!        robot to the tile seam on that side. Robot still at INIT.
 */
@Autonomous(name = "NorthBlue", group = "Autonomous")
public class NorthBlue extends LinearOpMode {

    static final String CODE_VERSION = "North Blue Dec 11 v2 (= South Red v5 turned around)";

    // ======================= HARDWARE NAMES (same as the TeleOps) =======================
    static final String INTAKE_NAME     = "intake";
    static final String INTAKE2_NAME    = "intake2";
    static final String OUTTAKE_NAME    = "outtake";
    static final String OUTTAKE2_NAME   = "outtake2";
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
    static final double ARM_LEFT_DOWN  = 0.240;
    static final double ARM_LEFT_UP    = 0.890;
    static final double ARM_RIGHT_DOWN = 0.740;
    static final double ARM_RIGHT_UP   = 0.110;
    static final double STOPPER_CLOSED = 0.320;   // measured Dec 9
    static final double STOPPER_OPEN   = 0.110;   // measured Dec 9
    static final double RGB_RED   = 0.309;
    static final double RGB_GREEN = 0.489;

    // ======================= FLYWHEEL (same as the TeleOps) =======================
    // TO MEASURE FROM THE WALL: every volley in this auto is shot with the robot's back on a wall, ~49 in from
    // the CELL. Put the robot at the START spot, shoot 4 by hand, and change this until all 4 go in.
    // 3030 is the TeleOp number (Dec 10). Set to 0 to use plain OUTTAKE_POWER (no speed control).
    static final double SHOOT_RPM = 3030;
    static final double OUTTAKE_POWER = 0.65;          // used when SHOOT_RPM = 0 or the encoder cable is out
    static final double TICKS_PER_REV = 28;            // goBILDA 6000 RPM bare motor encoder
    static final double FLY_kV = 1.0 / 2290.0;         // measured Dec 10: 65% -> 3186 RPM
    static final double FLY_kS = 0.0;
    static final double FLY_kP = 0.004;
    static final double FLY_kI = 0.012;
    static final double FLY_I_ZONE_RPM = 300;
    static final double FLY_I_RATE_RPM = 40;
    static final double FLY_I_WAIT_SEC = 0.8;
    static final double FLY_I_MAX      = 0.30;
    static final double READY_RPM_TOLERANCE = 60;      // "AT SPEED" within this many RPM
    static final double POLLEN_DROP_RPM = 60;
    static final double POLLEN_RISE_RPM = 30;

    // ======================= FIELD =======================
    static final double FIELD = 141.5;                 // inside wall to inside wall
    // The BLUE HIVE is straight ahead of the middle of the blue tile that touches the centre seam (tiles 70.75-94.75).
    static final double HIVE_X = 82.75;
    // TO MEASURE: robot centre (the middle of the 4 wheels) to the robot's BACK face. 8.64 is the number the
    // start pose already used. Only used for where the robot is told it starts.
    static final double ROBOT_BACK = 8.64;
    // Audience-wall shooting spot: 1.75 in to the RED side of the HIVE's middle, so the robot's side stays
    // ~1.5 in clear of the audience-wall FLOWER (which sits on the tile seam at x 94.75). Still 1.9 in from the
    // centre line. The CELL opening is ~20 in wide, so the shot lands 1.75 in off its middle.
    static final double SPOT_X = 81.0;
    static final double START_X = HIVE_X;
    static final double PRE_WALL_GAP_IN = 6.0;         // the path ends this far from the audience wall, then it backs in

    // Around the blue end of the HIVE: the bend point beside the HIVE's audience-side corner.
    static final double BEND_X = 119.5, BEND_Y = 37.5;

    // ======================= SHOOTING =======================
    // Never feed until the flywheel has been spinning this long (Dec 11). The FLOWER volleys start it early.
    static final double FLYWHEEL_SETTLE_SEC = 3.0;
    static final double SPINUP_MAX_SEC = 4.0;          // volley 1 (flywheel starts cold): feed anyway after this long
    static final double AIM_MAX_SEC    = 1.0;          // volleys 2-3: feed anyway after this long on the wall
    static final double AIM_TOLERANCE_DEG = 3.0;       // heading this close = aimed (the opening is ~+/-11 deg wide from 49 in)
    // TO MEASURE: long enough that the 4th Pollen has left before the stopper closes.
    static final double FEED_SEC = 1.0;

    // ======================= BACK ON THE WALL =======================
    static final double BACK_IN_POWER   = 0.40;        // backing the last PRE_WALL_GAP_IN onto the wall (was 0.30, Dec 11: faster)
    static final double WALL_PUSH_POWER = 0.08;        // light push that keeps the back on the wall while shooting
    static final double BACK_IN_MAX_SEC = 1.5;
    static final double SETTLED_IN_S    = 6.0;         // the drive back has to have stopped (not sliding sideways) before it backs in
    // Speed limit (in/s) on the last curve into the audience-wall spot, so it can't overshoot sideways towards the
    // centre line or the audience-wall FLOWER. (Pedro's own maxVelocityConstraint, only while that curve is driven.) 0 = no limit.
    // Dec 11: 30 -> 40 to get back from the FLOWERS faster. If it ever swings close to the centre line at the end
    // of that drive, put it back to 30.
    static final double WALL_APPROACH_IN_S = 40.0;

    // ======================= FLOWERS (creep numbers: Zack's Nov 13, from ZackAuto) =======================
    static final double FLOWER_STANDOFF_IN  = 26.0;    // robot CENTRE this far from the wall when the slow creep begins
    static final double CREEP_POWER         = 0.20;    // forward power while creeping in
    static final double HOLD_POWER          = 0.08;    // light push during the final hold
    static final double DOCK_MAX_SEC        = 2.5;     // longest creep; after this it collects wherever it is
    static final double STOPPED_IN_S        = 1.5;     // "against it" = slower than this...
    static final double STOPPED_SEC         = 0.15;    // ...for this long (not in the first 0.4 s)
    static final double ARM_DOWN_WITHIN_IN  = 30.0;    // ramp DOWN + intake ON once this close to the spot in front of it, and facing it
    static final double ARM_UP_AFTER_IN     = 8.0;     // ramp goes UP once it has backed this far out
    // Rocking on the FLOWER (Dec 11), ramp DOWN, intake on: hold FIRST_HOLD_SEC, then back off + push back in
    // SHAKE_TIMES times, then hold FINAL_HOLD_SEC and leave. About 1.5 s per FLOWER with 1 rock.
    // 1 rock (was 2): the 3 s flywheel wait before the preloads costs ~2.3 s, and the second rock (~0.75 s per
    // FLOWER) is the time the park needs back (simulation). Each extra rock adds ~0.75 s per FLOWER.
    static final double FIRST_HOLD_SEC      = 0.5;     // light push right after docking: the first Pollen roll in
    static final int    SHAKE_TIMES         = 1;
    static final double SHAKE_POWER         = 0.30;    // power for the back-off and the push back in
    static final double SHAKE_BACK_SEC      = 0.2;     // back-off time: about 1.5-2 in, including the coast...
    static final double SHAKE_BACK_IN       = 2.0;     // ...but never more than this (inches)
    static final double SHAKE_IN_MAX_SEC    = 0.7;     // longest push back in (stops early once it is against the FLOWER)
    static final double FINAL_HOLD_SEC      = 0.3;     // light push after the last rock, then it leaves
    // true = intake + transfer keep running from the FLOWER until the volley is fired (Dec 11).
    // false = they stop INTAKE_AFTER_SEC after leaving the FLOWER (the old way: Pollen could roll back out).
    static final boolean INTAKE_UNTIL_VOLLEY = true;
    static final double INTAKE_AFTER_SEC    = 1.5;

    // ======================= PARK =======================
    // Blue LOADING ZONE: against the blue wall, 2nd tile from the audience wall (y 22.75-46.75), 11 in deep.
    // PARK = at least partly in it. Here the robot's side is 3.2 in from the blue wall (not touching it, so LEAVE
    // still counts) and 7.8 in of the robot is inside the zone.
    static final Pose PARK = new Pose(130.0, 34.75, Math.toRadians(90));
    static final double PARK_TIMEOUT = 3.5;

    // ======================= END OF AUTO =======================
    static final double LEAVE_AT_SEC = 29.0;           // touching a wall at this time -> shoot what it has, step off
    static final double LEAVE_IN     = 3.0;


    /** Something it takes Pollen from. (wallX, wallY) = where it is on the wall; faceDeg = heading of a robot looking at it. */
    static final class Pickup {
        final String name;
        final boolean arm;
        final double wallX, wallY, faceDeg, standoff;
        final double toTimeout, backTimeout;   // longest drive there, and back to the audience wall (s)

        Pickup(String name, boolean arm, double wallX, double wallY, double faceDeg, double standoff,
               double toTimeout, double backTimeout) {
            this.name = name;
            this.arm = arm;
            this.wallX = wallX;
            this.wallY = wallY;
            this.faceDeg = faceDeg;
            this.standoff = standoff;
            this.toTimeout = toTimeout;
            this.backTimeout = backTimeout;
        }

        /** The spot in front of it where the creep begins, facing it. */
        Pose approach() {
            double f = Math.toRadians(faceDeg);
            return new Pose(wallX - standoff * Math.cos(f), wallY - standoff * Math.sin(f), f);
        }
    }

    // FLOWERS sit on tile seams: audience wall 94.75 in from the red wall, blue wall 94.75 in from the audience wall.
    static final Pickup AUDIENCE_FLOWER = new Pickup("AUDIENCE-wall FLOWER", true, 94.75, 0.0, 270, FLOWER_STANDOFF_IN, 4.0, 4.0);
    static final Pickup BLUE_FLOWER     = new Pickup("BLUE-wall FLOWER", true, FIELD, 94.75, 0, FLOWER_STANDOFF_IN, 3.5, 5.5);
    // The order it does them in (Dec 11): the side FLOWER first, then the one in front of the HIVE.
    private final Pickup[] plan = {BLUE_FLOWER, AUDIENCE_FLOWER};

    static final Pose START = new Pose(START_X, FIELD - ROBOT_BACK, Math.toRadians(270));

    enum Step { VOLLEY_WAIT, FEED, TO_PICKUP, DOCK, COLLECT, TO_WALL, BACK_IN, PARK, STEP_OFF, DONE }

    // ---- hardware ----
    private Follower follower;
    private DcMotorEx intake, intake2, outtake, outtake2;
    private ServoImplEx armLeft, armRight, stopper;
    private Servo rgbLight, rgbLight2;
    private double volts = 0;

    // ---- auto state ----
    private Step step = Step.VOLLEY_WAIT;
    private double autoStart = 0, stepStart = 0;
    private int volley = 1;                     // the volley it is about to shoot / shooting (1 = preloads)
    private int job = -1, nextPickup = 0;       // pickup in progress / next one
    private Pose approach = START, dockedAt = null;
    private boolean wasSlow = false, armDown = false, leaveDone = false, feeding = false, flywheelOn = false, keepIntake = false;
    private double slowSince = 0, feedEnd = 0, intakeOffAt = -1, phaseStart = 0;
    private int shakesDone = 0;
    private boolean shakeBack = true;           // rocking: true = backing off the FLOWER, false = pushing back in
    private boolean firstHoldDone = false;
    private String note = "-", shotText = "-";

    // ---- flywheel (copied from the TeleOps) ----
    private double flyRpm = 0, flyPower = 0, flyIntegral = 0, flyLastTime = -1, flyNearSince = 0, flyDeadSince = -1;
    private boolean flySatHigh = false, flySatLow = false, flyEncoderDead = false, flyWasOn = false;
    private final double[] hitBefore = new double[8], hitLow = new double[8], hitGap = new double[8];
    private int hitCount = 0, currentHit = -1;
    private boolean flyReached = false, flyArmed = false;
    private double flySmoothRpm = 0, flySteadySince = 0, flyBaseRpm = 0, flyLowRpm = 0, flySagSince = 0, flyLastHit = 0;
    private double flyOnSince = 0;              // when the flywheel was last switched on

    @Override
    public void runOpMode() {
        // Check every name first, so ALL missing ones show at once (names are case-sensitive)
        List<String> missing = new ArrayList<>();
        for (String n : new String[]{INTAKE_NAME, INTAKE2_NAME, OUTTAKE_NAME, OUTTAKE2_NAME}) {
            if (hardwareMap.tryGet(DcMotorEx.class, n) == null) missing.add(n);
        }
        for (String n : new String[]{ARM_LEFT_NAME, ARM_RIGHT_NAME, STOPPER_NAME}) {
            if (hardwareMap.tryGet(ServoImplEx.class, n) == null) missing.add(n);
        }
        if (!missing.isEmpty()) {
            throw new IllegalArgumentException("Not in the robot config (names are case-sensitive): \""
                    + String.join("\", \"", missing) + "\"");
        }

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        follower = Constants.create(hardwareMap);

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
        outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // the code does the speed control, not the hub
        outtake2 = hardwareMap.get(DcMotorEx.class, OUTTAKE2_NAME);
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

        follower.setPose(START);
        stopper.setPosition(STOPPER_CLOSED);
        setArm(false);                                       // ramp UP: inside 18 in
        setLights(RGB_RED);

        while (opModeInInit()) {
            follower.update();                               // reads the Pinpoint (motors stay off)
            updateBattery();
            telemetry.addLine("North Blue: preloads, BLUE (side) FLOWER, AUDIENCE FLOWER (all shot from the walls), then PARK");
            telemetry.addLine("BACK FLAT on the REAR wall, centred on the tile in front of the BLUE HIVE, robot STILL");
            telemetry.addData("Code version", CODE_VERSION);
            telemetry.addData("Pose", poseText());
            telemetry.addData("Battery", String.format(Locale.US, "%.2f V%s", volts, volts > 0 && volts < 12.5 ? "  <- CHARGE ME" : ""));
            telemetry.update();
        }
        if (isStopRequested()) return;

        startAuto();
        while (opModeIsActive()) {
            tick();
        }

        outtake.setPower(0);
        outtake2.setPower(0);
        stopIntake();
    }

    /** START pressed: spin up and shoot the preloads from the rear wall. */
    private void startAuto() {
        autoStart = now();
        follower.setPose(START);                             // in case it was nudged during INIT
        flywheelOn = true;
        volley = 1;
        setStep(Step.VOLLEY_WAIT);
    }

    /** One loop of the auto. */
    private void tick() {
        updateFollower();
        updateBattery();
        double t = now() - autoStart;

        if (feeding && now() > feedEnd) endFeed();

        // LEAVE: touching the wall at the end of AUTO = no LEAVE points. Shoot whatever it has, then step off.
        if (!leaveDone && t > LEAVE_AT_SEC && touchingWall()) {
            if ((step == Step.BACK_IN || step == Step.VOLLEY_WAIT) && !feeding) {
                shotText = "volley " + (step == Step.BACK_IN ? volley + 1 : volley) + ": out of time, shooting now";
                beginFeed();
            }
            note = String.format(Locale.US, "%.1f s: stepped off the wall for LEAVE (was %s)", t, step);
            stepOff(step == Step.DOCK || step == Step.COLLECT);
        }

        Pickup p = job >= 0 ? plan[job] : null;
        switch (step) {
            case VOLLEY_WAIT: {
                pushOnWall();
                flywheelOn = true;
                double err = headingErrorDeg(shootHeadingDeg());
                boolean aimed = Math.abs(err) < AIM_TOLERANCE_DEG;
                boolean atSpeed = flywheelReady();
                boolean settled = now() - flyOnSince >= FLYWHEEL_SETTLE_SEC;   // spinning for 3 s (Dec 11)
                double limit = volley == 1 ? SPINUP_MAX_SEC : AIM_MAX_SEC;
                if (settled && ((aimed && atSpeed) || stepTime() > limit)) {
                    shotText = String.format(Locale.US, "volley %d at %.1f s (flywheel on %.1f s): %s, %s", volley, t, now() - flyOnSince,
                            aimed ? "aimed" : String.format(Locale.US, "%.1f deg off (timed out)", err),
                            atSpeed ? "at speed" : "NOT at speed (timed out)");
                    beginFeed();
                    setStep(Step.FEED);
                }
                break;
            }
            case FEED: {
                pushOnWall();
                if (!feeding) {                              // FEED_SEC is over
                    if (nextPickup < plan.length) {
                        beginPickup();
                    } else {
                        note = String.format(Locale.US, "all %d volleys done at %.1f s, parking", volley, t);
                        beginPark();
                    }
                }
                break;
            }
            case TO_PICKUP: {
                Pose here = follower.pose();
                double dist = here.distance(approach);
                double headErr = Math.abs(Angle.normalizeSigned(approach.heading() - here.heading()));
                if (dist < ARM_DOWN_WITHIN_IN && headErr < Math.toRadians(35)) {
                    runIntake(1.0);                          // only near it, so it can't pick up a stray 5th Pollen on the way
                    if (p.arm) setArm(true);
                }
                // in front of it and facing it: the drive is over and it is close, or it is right on the spot
                // (heading within 4 deg and done turning first, so it creeps in square instead of swinging past)
                boolean still = Math.abs(follower.velocity().omega) < Math.toRadians(30);
                boolean lined = headErr < Math.toRadians(4) && still && (dist < 2.0 || (!follower.following() && dist < 4.0));
                if (lined || stepTime() > p.toTimeout) {
                    if (!lined) note = p.name + ": drive timed out, creeping in from where it is";
                    runIntake(1.0);
                    if (p.arm) setArm(true);
                    wasSlow = false;
                    setStep(Step.DOCK);
                }
                break;
            }
            case DOCK: {
                creep(CREEP_POWER, p.wallX, p.wallY, approach.heading());
                boolean slow = stepTime() > 0.4 && Math.abs(forwardSpeed()) < STOPPED_IN_S;
                if (slow && !wasSlow) slowSince = now();
                wasSlow = slow;
                boolean against = slow && now() - slowSince > STOPPED_SEC;
                if (against || stepTime() > DOCK_MAX_SEC) {
                    dockedAt = follower.pose();
                    if (!against) note = p.name + ": never stopped against it (timed out)";
                    flywheelOn = true;                       // spin up now: it is at speed by the time it is on the wall
                    shakesDone = 0;
                    shakeBack = true;
                    firstHoldDone = false;
                    phaseStart = now();
                    setStep(Step.COLLECT);
                }
                break;
            }
            case COLLECT: {
                runIntake(1.0);
                double phase = now() - phaseStart;
                if (!firstHoldDone) {                        // first: a light push while the first Pollen roll in
                    creep(HOLD_POWER, p.wallX, p.wallY, approach.heading());
                    if (phase > FIRST_HOLD_SEC) {
                        firstHoldDone = true;
                        phaseStart = now();
                    }
                } else if (shakesDone < SHAKE_TIMES) {
                    if (shakeBack) {                         // back off the FLOWER
                        creep(-SHAKE_POWER, p.wallX, p.wallY, approach.heading());
                        if (backedOff() >= SHAKE_BACK_IN || phase > SHAKE_BACK_SEC) {
                            shakeBack = false;
                            wasSlow = false;
                            phaseStart = now();
                        }
                    } else {                                 // push back in until it is against it again
                        creep(SHAKE_POWER, p.wallX, p.wallY, approach.heading());
                        // "against it again" = stopped AND back where it docked (not just turning round from the back-off)
                        boolean slow = phase > 0.2 && Math.abs(forwardSpeed()) < STOPPED_IN_S && backedOff() < 1.0;
                        if (slow && !wasSlow) slowSince = now();
                        wasSlow = slow;
                        if ((slow && now() - slowSince > 0.1) || phase > SHAKE_IN_MAX_SEC) {
                            shakesDone++;
                            shakeBack = true;
                            phaseStart = now();
                        }
                    }
                } else {                                     // final light push, then leave
                    creep(HOLD_POWER, p.wallX, p.wallY, approach.heading());
                    if (phase > FINAL_HOLD_SEC) {
                        intakeOffAt = INTAKE_UNTIL_VOLLEY ? -1 : now() + INTAKE_AFTER_SEC;
                        follower.follow(pathToWall(p, follower.pose()));
                        setStep(Step.TO_WALL);
                    }
                }
                break;
            }
            case TO_WALL: {
                if (intakeOffAt > 0 && now() > intakeOffAt) {
                    stopIntake();
                    intakeOffAt = -1;
                }
                Pose pre = preWall();
                boolean arrived = !follower.following() && follower.pose().distance(pre) < 3.0
                        && speed() < SETTLED_IN_S && Math.abs(headingErrorDeg(90)) < 6;
                if (arrived || stepTime() > p.backTimeout) {
                    if (!arrived) note = "drive back to the wall timed out, backing in from where it is";
                    wasSlow = false;
                    setStep(Step.BACK_IN);
                }
                break;
            }
            case BACK_IN: {
                if (intakeOffAt > 0 && now() > intakeOffAt) {
                    stopIntake();
                    intakeOffAt = -1;
                }
                creep(-BACK_IN_POWER, SPOT_X, 0.0, Math.toRadians(90));
                boolean slow = stepTime() > 0.3 && Math.abs(forwardSpeed()) < STOPPED_IN_S;
                if (slow && !wasSlow) slowSince = now();
                wasSlow = slow;
                boolean against = slow && now() - slowSince > STOPPED_SEC;
                if (against || stepTime() > BACK_IN_MAX_SEC) {
                    if (!INTAKE_UNTIL_VOLLEY) stopIntake();   // otherwise it keeps running until the volley (feed) is over
                    intakeOffAt = -1;
                    volley++;
                    setStep(Step.VOLLEY_WAIT);
                }
                break;
            }
            case PARK: {
                if (!follower.following() || stepTime() > PARK_TIMEOUT) {
                    follower.hold(follower.following() ? follower.pose() : PARK);
                    note = String.format(Locale.US, "parked at %.1f s", t);
                    setStep(Step.DONE);
                }
                break;
            }
            case STEP_OFF: {
                if (!follower.following() || stepTime() > 1.2) {
                    follower.hold(follower.pose());
                    setStep(Step.DONE);
                }
                break;
            }
            case DONE:
                if (!feeding) {
                    flywheelOn = false;
                    if (!keepIntake) stopIntake();          // stepped off a FLOWER: keep pulling Pollen in
                }
                break;
        }

        // The ramp comes UP by itself once the robot has backed clear of the FLOWER.
        if (armDown && step != Step.TO_PICKUP && step != Step.DOCK && step != Step.COLLECT
                && (dockedAt == null || follower.pose().distance(dockedAt) > ARM_UP_AFTER_IN)) {
            setArm(false);
        }

        updateFlywheel(flywheelOn);

        telemetry.addData("Code version", CODE_VERSION);
        telemetry.addData("Step", String.format(Locale.US, "%s%s  (%.1f s in step, %.1f s total)", step,
                p != null && (step == Step.TO_PICKUP || step == Step.DOCK || step == Step.COLLECT) ? " - " + p.name : "", stepTime(), t));
        telemetry.addData("Pose", poseText());
        telemetry.addData("Shot", shotText);
        telemetry.addData("Outtake", flywheelText());
        telemetry.addData("Pollen log", pollenLog());
        telemetry.addData("Ramp", armDown ? "DOWN" : "UP");
        telemetry.addData("Note", note);
        telemetry.addData("Battery", String.format(Locale.US, "%.2f V", volts));
        telemetry.update();
    }

    // ======================= STEPS =======================

    private void setStep(Step s) {
        step = s;
        stepStart = now();
    }

    private double stepTime() {
        return now() - stepStart;
    }

    /** Drive to the spot in front of the next FLOWER. The intake and ramp wait until it is close. */
    private void beginPickup() {
        job = nextPickup++;
        approach = plan[job].approach();
        flywheelOn = false;
        dockedAt = null;
        follower.follow(pathToPickup(plan[job], follower.pose()));
        setStep(Step.TO_PICKUP);
    }

    /** All volleys done: everything off, drive into the LOADING ZONE. */
    private void beginPark() {
        flywheelOn = false;
        stopIntake();
        follower.follow(pathToPark(follower.pose()));
        setStep(Step.PARK);
    }

    /** How far it has backed away from where it docked, along the way it faces (inches). */
    private double backedOff() {
        Pose q = follower.pose();
        double h = q.heading();
        return (dockedAt.x() - q.x()) * Math.cos(h) + (dockedAt.y() - q.y()) * Math.sin(h);
    }

    /** Touching a wall (or a FLOWER) right now? */
    private boolean touchingWall() {
        return step == Step.VOLLEY_WAIT || step == Step.FEED || step == Step.BACK_IN
                || step == Step.DOCK || step == Step.COLLECT;
    }

    /** Move LEAVE_IN straight away from the wall: forwards if its back is on it, backwards if its nose is. */
    private void stepOff(boolean noseIn) {
        Pose here = follower.pose();
        double h = here.heading(), dir = noseIn ? -1 : 1;
        Pose to = new Pose(here.x() + dir * LEAVE_IN * Math.cos(h), here.y() + dir * LEAVE_IN * Math.sin(h), h);
        follower.follow(Paths.line(here, to).heading(Interpolator.constant(h)));
        keepIntake = noseIn;
        leaveDone = true;
        setStep(Step.STEP_OFF);
    }

    private double shootHeadingDeg() {
        return volley == 1 ? 270 : 90;
    }

    /** Light push backwards: keeps the back on the wall, the heading square and the robot in line with the HIVE. */
    private void pushOnWall() {
        if (volley == 1) creep(-WALL_PUSH_POWER, START_X, FIELD, Math.toRadians(270));
        else creep(-WALL_PUSH_POWER, SPOT_X, 0.0, Math.toRadians(90));
    }

    /** Where the drive back to the audience wall ends: PRE_WALL_GAP_IN off the wall, already facing the HIVE. */
    private static Pose preWall() {
        return new Pose(SPOT_X, ROBOT_BACK + PRE_WALL_GAP_IN, Math.toRadians(90));
    }

    /**
     * Drives slowly with the wheels under direct power (not a path), so it can lean on a FLOWER or the wall
     * without the path follower fighting to reach an exact spot. + power = forwards, - = backwards.
     * It still steers: turns to keep the heading, and slides sideways to stay lined up with (tx, ty).
     * (Zack's creep from ZackAuto.)
     */
    private void creep(double power, double tx, double ty, double headingRad) {
        Pose p = follower.pose();
        double headingError = Angle.normalizeSigned(headingRad - p.heading());                              // + = must turn LEFT
        double leftError = -(tx - p.x()) * Math.sin(p.heading()) + (ty - p.y()) * Math.cos(p.heading());    // + = (tx, ty) is to its LEFT
        double turn = clamp(0.8 * headingError, 0.25);
        double strafe = clamp(0.04 * leftError, 0.15);
        follower.manual(power * batteryScale(), strafe, turn);
    }

    // ======================= PATHS =======================
    // Every point here is South Red's turned half a turn: (x, y) -> (141.5 - x, 141.5 - y), heading + 180.
    // South Red's were checked against the walls, the HIVE's feet, both FLOWERS (taken as 8 in wide, 6 in deep)
    // and the centre line, with the robot 9.23 in centre-to-front, 8.64 centre-to-back, 16.6 in wide. Closest:
    // ~4.5 in (HIVE / FLOWER bodies), ~1.5 in (robot's side to the audience-wall FLOWER), ~1.9 in (centre line
    // at the audience-wall spot). It never drives UNDER the HIVE and never crosses the centre line (G402).

    private static Pose pt(double x, double y) {
        return new Pose(x, y, 0);                            // control point: heading not used
    }

    /** Drive from `from` to the spot in front of pickup p, facing it. */
    private Path pathToPickup(Pickup p, Pose from) {
        Pose a = p.approach();
        Pose bend = pt(BEND_X, BEND_Y);
        if (p == AUDIENCE_FLOWER) {
            if (from.y() > FIELD - 40) {
                // from the START: round the blue end of the HIVE, facing 270 the whole way
                return Paths.curve(from, pt(131.5, 107.5), pt(121.5, 29.5), a).heading(turning(from.heading(), 270, 0, 1, 0));
            }
            // from the audience-wall spot: straight out from the wall, then turning RIGHT (away from the centre line)
            // round to face the FLOWER. The turn waits until it has moved over, so no corner reaches the centre line.
            return Paths.curve(from, pt(SPOT_X, 21.5), pt(103.5, 33.5), a).heading(turning(from.heading(), 270, 0.3, 0.8, -1));
        }
        if (from.y() > FIELD - 40) {
            // START -> BLUE FLOWER: off the wall towards the blue side, turning LEFT to face the blue wall
            // (the turn waits until it has moved away from the centre line and the wall)
            return Paths.curve(from, pt(93.5, 121.5), pt(109.5, 101.5), a).heading(turning(from.heading(), 0, 0.2, 0.65, +1));
        }
        // audience wall -> BLUE FLOWER: straight out from the wall, round the HIVE's audience-side corner, up the blue side
        return Paths.path(
                Paths.curve(from, pt(SPOT_X, 31.5), pt(109.5, 33.5), bend).heading(turning(from.heading(), 45, 0.2, 1, 0)),
                Paths.curve(bend, pt(127.5, 49.5), pt(117.5, 79.5), a).heading(turning(Math.toRadians(45), 0, 0, 0.8, 0)));
    }

    /**
     * Drive from where it collected (pickup p) to PRE_WALL_GAP_IN off the audience wall, facing the HIVE (90).
     * The last part of every one is a single gentle curve whose end runs straight down x = SPOT_X, so it
     * arrives square and Pedro brakes for the real end (it doesn't swing sideways towards the centre line).
     */
    private Path pathToWall(Pickup p, Pose from) {
        Pose pre = preWall();
        Pose bend = pt(BEND_X, BEND_Y);
        Interpolator facing90 = Interpolator.constant(Math.toRadians(90));
        Path downToWall = capped(Paths.curve(bend, pt(111.5, 29.5), pt(SPOT_X, 35.5), pre).heading(facing90));
        if (p == AUDIENCE_FLOWER) {
            // AUDIENCE FLOWER -> wall: backs straight out, turns around (left) in the middle of the drive
            return capped(Paths.curve(from, pt(from.x() - 0.75, from.y() + 12.3), pt(SPOT_X, 33.5), pre)
                    .heading(turning(from.heading(), 90, 0.2, 0.6, +1)));
        }
        // BLUE FLOWER -> wall: backs straight out, turns to 90 while going down the blue side
        return Paths.path(
                Paths.curve(from, pt(from.x() - 15, from.y()), pt(125.5, 61.5), bend).heading(turning(from.heading(), 90, 0.15, 1, +1)),
                downToWall);
    }

    /** Speed limit on the last curve into the audience-wall spot (none if WALL_APPROACH_IN_S is 0). */
    private static Path capped(Path path) {
        return WALL_APPROACH_IN_S > 0 ? path.with(Constants.foresightConfig.maxVelocityConstraint.at(WALL_APPROACH_IN_S)) : path;
    }

    /** Audience wall -> LOADING ZONE: straight out from the wall, then across behind the HIVE, facing 90 the whole way. */
    private Path pathToPark(Pose from) {
        return Paths.curve(from, pt(SPOT_X, 27.5), pt(107.5, 35.5), PARK).heading(turning(from.heading(), 90, 0, 1, 0));
    }

    /**
     * Heading during a drive: from fromRad to toDeg, turning only between `begin` and `end` (fractions of the
     * drive's length). dir: +1 = turn LEFT, -1 = turn RIGHT, 0 = the short way. dir only matters for a turn of
     * more than 150 deg, so a tiny heading error can never turn into a full spin.
     */
    private static Interpolator turning(double fromRad, double toDeg, double begin, double end, int dir) {
        double d = Angle.normalizeSigned(Math.toRadians(toDeg) - fromRad);
        if (Math.abs(d) > Math.toRadians(150)) {
            if (dir > 0 && d < 0) d += 2 * Math.PI;
            if (dir < 0 && d > 0) d -= 2 * Math.PI;
        }
        final double delta = d, h0 = fromRad;
        return (curve, c) -> Angle.normalize(h0 + delta * Math.max(0, Math.min(1, (c - begin) / (end - begin))));
    }

    // ======================= MECHANISMS =======================

    /** Stopper open + transfer running for FEED_SEC (like D-pad UP + Square in TeleOp). */
    private void beginFeed() {
        resetPollenLog();
        stopper.setPosition(STOPPER_OPEN);
        runIntake(1.0);
        setLights(RGB_GREEN);
        feeding = true;
        feedEnd = now() + FEED_SEC;
    }

    private void endFeed() {
        feeding = false;
        flywheelOn = false;
        stopIntake();
        stopper.setPosition(STOPPER_CLOSED);
        setLights(RGB_RED);
    }

    private void runIntake(double power) {
        intake.setPower(power);
        intake2.setPower(power);
    }

    private void stopIntake() {
        intake.setPower(0);
        intake2.setPower(0);
    }

    private void setArm(boolean down) {
        armDown = down;
        double t = down ? 0.0 : 1.0;                         // 0 = DOWN, 1 = UP (same as Comp2_SOUTH_Red's setRamp)
        armLeft.setPosition(ARM_LEFT_DOWN + t * (ARM_LEFT_UP - ARM_LEFT_DOWN));
        armRight.setPosition(ARM_RIGHT_DOWN + t * (ARM_RIGHT_UP - ARM_RIGHT_DOWN));
    }

    private void setLights(double color) {
        if (rgbLight != null) rgbLight.setPosition(color);
        if (rgbLight2 != null) rgbLight2.setPosition(color);
    }

    // ======================= SMALL HELPERS =======================

    /** Seconds. (A method so the test simulation can run its own clock.) */
    protected double now() {
        return System.nanoTime() / 1e9;
    }

    /** (A method so the test simulation can step the follower with its own clock.) */
    protected void updateFollower() {
        follower.update();
    }

    private double speed() {
        return Math.hypot(follower.velocity().vx, follower.velocity().vy);
    }

    /** Speed along the way the robot faces (+ = forwards). "Stopped against it" only looks at this, so sliding sideways doesn't count. */
    private double forwardSpeed() {
        double h = follower.pose().heading();
        return follower.velocity().vx * Math.cos(h) + follower.velocity().vy * Math.sin(h);
    }

    /** + = it still has to turn LEFT to face targetDeg. */
    private double headingErrorDeg(double targetDeg) {
        return Math.toDegrees(Angle.normalizeSigned(Math.toRadians(targetDeg) - follower.pose().heading()));
    }

    private static double clamp(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }

    private String poseText() {
        Pose p = follower.pose();
        return String.format(Locale.US, "x %.1f  y %.1f  heading %.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
    }

    // ======================= COPIED FROM THE TELEOPS (flywheel speed control, Pollen log, battery) =======================

    private boolean flywheelReady() {
        return SHOOT_RPM <= 0 || flyEncoderDead || Math.abs(SHOOT_RPM - flyRpm) < READY_RPM_TOLERANCE;
    }

    /**
     * Holds the flywheel at SHOOT_RPM (V2's Flywheel PIDF): power = (feedforward + P + I) x 12 V / battery.
     * A Pollen slowing the wheel -> P pushes harder at once, then eases off as the wheel comes back.
     * I slowly learns the power it really needs, and pauses right after a Pollen hit.
     */
    private void updateFlywheel(boolean on) {
        double now = now();
        double dt = flyLastTime > 0 ? Math.min(now - flyLastTime, 0.1) : 0;
        flyLastTime = now;
        double tps = Math.abs(outtake.getVelocity());            // the wheel only spins one way
        flyRpm = tps / TICKS_PER_REV * 60.0;
        if (on && !flyWasOn) {                                   // flywheel just turned on: fresh Pollen log
            flyOnSince = now;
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
            flyPower = Math.min(1.0, OUTTAKE_POWER * batteryScale());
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

    /** V2's ball log: each sudden drop = one Pollen. */
    private void logPollen(double dt, double now) {
        if (flyArmed) {
            double diff = flyRpm - flyBaseRpm;
            if (diff < -POLLEN_DROP_RPM) {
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
            } else if (diff > 35) {
                flyBaseRpm += (1 - Math.exp(-dt / 0.04)) * diff;
                flySagSince = now;
            } else if (diff >= -35) {
                flyBaseRpm += (1 - Math.exp(-dt / 0.15)) * diff;
                flySagSince = now;
            } else if (now - flySagSince > 0.4) {
                flyBaseRpm = flyRpm;
                flySagSince = now;
            }
        } else {
            flyLowRpm = Math.min(flyLowRpm, flyRpm);
            if (currentHit >= 0) hitLow[currentHit] = flyLowRpm;
            if (flyRpm > flyLowRpm + POLLEN_RISE_RPM) {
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
        flySagSince = now();
    }

    /** e.g. "1) 3030 (-310)  2) 3020 (-330, +0.06s)". ONE entry with a huge drop = several Pollen too close together. */
    private String pollenLog() {
        if (hitCount == 0) return "no Pollen yet (clears at each volley)";
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < hitCount; i++) {
            sb.append(i + 1).append(") ").append(Math.round(hitBefore[i])).append(" (-").append(Math.round(hitBefore[i] - hitLow[i]));
            if (i > 0) sb.append(String.format(Locale.US, ", +%.2fs", hitGap[i]));
            sb.append(")  ");
        }
        return sb.toString().trim();
    }

    private String flywheelText() {
        if (flyPower == 0 && !flywheelOn) return "OFF";
        if (flyEncoderDead) return String.format(Locale.US, "%.0f%% POWER - outtake encoder reads 0, check its cable (%.0f RPM)", OUTTAKE_POWER * 100, flyRpm);
        if (SHOOT_RPM <= 0) return String.format(Locale.US, "%.0f%% POWER (sending %.2f), no speed control | %.0f RPM", OUTTAKE_POWER * 100, flyPower, flyRpm);
        return String.format(Locale.US, "%.0f / %.0f RPM %s | power %.2f", flyRpm, SHOOT_RPM,
                Math.abs(SHOOT_RPM - flyRpm) < READY_RPM_TOLERANCE ? "AT SPEED" : (flySatHigh ? "catching up (full power)" : "..."), flyPower);
    }

    private void updateBattery() {
        double raw = 0;
        for (VoltageSensor v : hardwareMap.getAll(VoltageSensor.class)) {
            double x = v.getVoltage();
            if (x > 5.0 && (raw == 0 || x < raw)) raw = x;
        }
        if (raw > 0) volts = volts == 0 ? raw : volts + 0.2 * (raw - volts);
    }

    /** 12 V / battery: makes the flywheel and the creep act the same on a full or a tired battery. */
    private double batteryScale() {
        return 12.0 / Math.max(volts, 9.0);
    }
}