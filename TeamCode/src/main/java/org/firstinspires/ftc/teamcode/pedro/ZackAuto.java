package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.List;

/*
 * ZackAuto - the shared code behind all four of Zack's autos:
 *     "zack red north"   (ZackRedNorth.java)      "zack red south"   (ZackRedSouth.java)
 *     "zack blue north"  (ZackBlueNorth.java)     "zack blue south"  (ZackBlueSouth.java)
 * Those four files only hold the FIELD POSITIONS and the alliance colour. Everything the robot
 * DOES is in this file, so a fix here fixes all four. This file is not an OpMode by itself - it
 * does not show up on the Driver Hub.
 *
 * WHAT EVERY AUTO DOES
 *   1. Flywheel starts spinning at SHOOT_RPM the moment you press START.
 *   2. Drives from START to the SHOOT spot (a short move off the wall = LEAVE points).
 *   3. Shoots STRAIGHT AHEAD, with no turn. THE LIMELIGHT IS NOT USED IN AUTO (Nov 14). Each HIVE
 *      is straight ahead of the tile its robot starts on, so the SHOOT spots are on that same line
 *      and the Pinpoint just holds the robot square. So the aim is only as good as where you put
 *      the robot at the start: back flat on the wall, 3 in from the tile seams.
 *      (A position's file CAN add an aimAt(x, y) line under a shoot line to make it turn to a point.)
 *   4. When it is on that heading AND the flywheel is at speed: stopper OPEN (lights green) + intake 100%,
 *      exactly like D-pad UP + Square in the TeleOp. Stops after 4 balls, or after FEED_MAX_SEC.
 *
 *   THEN, FOR EACH flower(...) OR garden(...) LINE IN THE POSITION'S FILE, IN ORDER:
 *   5. Intake on, drives to just in front of it, facing it. (FLOWER: arm DOWN. GARDEN: arm stays UP.)
 *   6. Creeps forward at low power until the robot stops against it, then keeps a light push
 *      while the intake pulls the POLLEN in (stopper closed).
 *   7. Backs straight out, arm UP once it is clear, drives to the SHOOT spot that was set above
 *      that line in the file, aims, and shoots what it collected.
 *
 *   8. Stopper closed, intake and flywheel off, drives to PARK and holds there.
 *   Every step has a time limit, so it can never get stuck waiting. And whatever it is doing, it
 *   leaves for PARK at the last moment that still gets it there before 30 seconds.
 *
 * BEFORE EVERY MATCH (during INIT, on the Driver Hub):
 *   - "Code version" must say Nov 14 - NO LIMELIGHT.
 *   - "Battery" 12.5 V or more.
 *
 * Uses the same Flywheel, Stopper and SETTINGS as the TeleOp (AxonTeleOp.java).
 * No buttons: robots can't be driven during AUTO.
 */
public abstract class ZackAuto extends LinearOpMode {

    // ============ FILLED IN BY EACH POSITION'S FILE (in its settings() method) ============
    // Field positions are in inches and degrees, in Pedro field coordinates - the same numbers the
    // Pedro Pathing Visualizer shows:
    //   x = inches from the INSIDE of the RED alliance wall, y = inches from the INSIDE of the AUDIENCE wall,
    //   heading 0 = facing the BLUE wall, 90 = facing away from the audience,
    //   180 = facing the RED wall, 270 = facing the audience.
    // THE FLOOR IS 141.5 in FROM WALL TO WALL, NOT 144. The tiles are 24 in, but the walls sit on the
    // outer 1.25 in of the edge tiles. So the tile seams are at 22.75, 46.75, 70.75 (the centre line),
    // 94.75 and 118.75, and the far walls are at 141.5.
    protected String title = "zack auto";
    protected HiveTarget.Alliance alliance = HiveTarget.Alliance.RED;
    protected double startX, startY, startHeading;
    protected double shootX, shootY, shootHeading;     // the FIRST shoot spot (the preloads)
    protected double parkX, parkY;
    protected boolean park = true;                     // false = stay where it is after the last volley

    /** A place it shoots from. */
    protected static class Spot {
        double x, y, headingDeg;
        double aimDeg;                                 // the heading it SHOOTS on (= headingDeg unless aimAt(...) was given)
        double aimX = Double.NaN, aimY = Double.NaN;   // the point on the field it shoots at
        boolean parkBends = false;                     // true = parking from here bends around something
        double parkViaX, parkViaY;
    }
    /** Something it collects POLLEN from: a FLOWER (arm down) or a GARDEN (arm stays up). */
    protected static class Pickup {
        String name;
        boolean arm;
        double x, y, faceDeg;                          // where it is on the wall + the heading of a robot looking at it
        Spot spot;                                     // where it shoots what it collected
        double[] via = {};                             // bend points (x, y, x, y, ...) for the drive TO it (empty = the drive works them out itself)
        double[] around = {};                          // bend points (x, y, x, y, ...) for the drive from here to that spot
        boolean hasLateVia = false;                    // bend point for parking straight from here when time runs out
        double lateViaX, lateViaY;
    }
    protected final List<Spot> spots = new ArrayList<>();
    protected final List<Pickup> plan = new ArrayList<>();

    /** Each position's file fills this in. THE ORDER OF THE LINES IS THE ORDER THE ROBOT DOES THEM. */
    protected abstract void settings();

    /** Where the robot is placed: x, y, and the way it faces. */
    protected void start(double x, double y, double headingDeg) { startX = x; startY = y; startHeading = headingDeg; }
    /**
     * A spot it shoots from. The first shoot(...) line is where the preloads go from. Every
     * flower(...) / garden(...) line shoots from the shoot(...) line most recently above it.
     * Should be the distance from the HIVE you shoot from in TeleOp (one fixed SHOOT_RPM).
     */
    protected void shoot(double x, double y, double headingDeg) {
        Spot s = new Spot(); s.x = x; s.y = y; s.headingDeg = headingDeg; s.aimDeg = headingDeg;
        if (spots.isEmpty()) { shootX = x; shootY = y; shootHeading = headingDeg; }
        spots.add(s);
    }
    /**
     * For the shoot line just above: the point on the field it shoots AT (the middle of the CELL).
     * The robot turns to face that point before it shoots. No aimAt line = it shoots straight ahead.
     */
    protected void aimAt(double x, double y) {
        Spot s = spots.get(spots.size() - 1);
        s.aimX = x; s.aimY = y;
        s.aimDeg = Math.toDegrees(Math.atan2(y - s.y, x - s.x));
    }
    /** Fetch the POLLEN from this FLOWER (arm down). x, y = where it is fixed to the wall. faceDeg = heading of a robot looking at it. */
    protected void flower(double x, double y, double faceDeg) { addPickup("FLOWER", true, x, y, faceDeg); }
    /** Fetch the POLLEN lying against the wall in the GARDEN (arm up). x, y = the point on the wall the robot drives at. */
    protected void garden(double x, double y, double faceDeg) { addPickup("GARDEN", false, x, y, faceDeg); }
    private void addPickup(String name, boolean arm, double x, double y, double faceDeg) {
        Pickup p = new Pickup(); p.name = name; p.arm = arm; p.x = x; p.y = y; p.faceDeg = faceDeg;
        p.spot = spots.get(spots.size() - 1);
        plan.add(p);
    }
    /** For the flower/garden line just above: bend points for the drive TO it (x, y, x, y, ...). Used when the HIVE is in the way. */
    protected void driveVia(double... xy) { plan.get(plan.size() - 1).via = xy; }
    /** For the flower/garden line just above: bend points for its drive to the SHOOT spot (x, y, x, y, ...). Used to go AROUND the HIVE. */
    protected void around(double... xy) { plan.get(plan.size() - 1).around = xy; }
    /** For the flower/garden line just above: if time runs out there, park by bending towards this point. */
    protected void lateParkVia(double x, double y) { Pickup p = plan.get(plan.size() - 1); p.hasLateVia = true; p.lateViaX = x; p.lateViaY = y; }
    /** Where it parks: its alliance's LOADING ZONE (the robot only has to be PARTLY inside). */
    protected void park(double x, double y) { parkX = x; parkY = y; }
    /** For the shoot line most recently above: parking from that spot bends towards this point, to go AROUND the HIVE frame. */
    protected void parkVia(double x, double y) { Spot s = spots.get(spots.size() - 1); s.parkBends = true; s.parkViaX = x; s.parkViaY = y; }
    /** Don't park: stay where it is after the last volley. */
    protected void noPark() { park = false; }

    // ============ SHARED BY ALL FOUR AUTOS ============
    // Time limits (seconds). Each step moves on when it is done OR when its time runs out.
    static final double DRIVE_TIMEOUT     = 3.0;  // START -> SHOOT
    static final double SETTLE_SPEED_IN_S = 2.0;  // "stopped" = moving slower than this
    static final double SETTLE_DIST_IN    = 1.5;  // "arrived" = this close to SHOOT
    static final double AIM_TIMEOUT       = 2.0;  // turning to the CELL: shoot anyway after this long
    static final double SPINUP_TIMEOUT    = 4.0;  // from START: shoot even if the flywheel isn't "at speed" yet
    static final double FEED_MAX_SEC      = 3.0;  // most time the intake feeds for
    static final double FEED_AFTER_4_SEC  = 0.4;  // after the 4th ball is seen, keep feeding this long (in case one is stuck)
    static final double FEED_QUIET_SEC    = 1.0;  // collected pollen only: no ball seen for this long = it's empty, stop feeding
    static final double PARK_TIMEOUT      = 8.0;  // the longest park drive (south start -> far loading zone) is ~9 ft

    // ---- FLOWER and GARDEN ----
    // The creep and collect numbers are the ones Zack ran on Nov 13. The GARDEN ones are first guesses.
    static final double FLOWER_STANDOFF_IN    = 26.0; // robot CENTRE this far from the wall when the slow creep begins. Far enough that the arm can't swipe the FLOWER while the robot is still turning, close enough that its tail is clear of the HIVE frame's foot. (Was 30.)
    static final double GARDEN_STANDOFF_IN    = 22.0; // same for the GARDEN (no arm to worry about)
    static final double FLOWER_CREEP_POWER    = 0.20; // forward power while creeping in (0 to 1). Gentle on the arm.
    static final double FLOWER_HOLD_POWER     = 0.08; // light push that keeps it there while the intake works
    static final double FLOWER_DOCK_MAX_SEC   = 2.5;  // longest creep. After this it collects wherever it is.
    static final double FLOWER_STOPPED_IN_S   = 1.5;  // "against it" = slower than this...
    static final double FLOWER_STOPPED_SEC    = 0.15; // ...for this long (and not in the first 0.4 s of the creep)
    static final double FLOWER_COLLECT_SEC    = 1.5;  // FLOWER: how long the intake gets to pull the pollen in
    static final double GARDEN_COLLECT_SEC    = 1.0;  // GARDEN: the same (the pollen is already on the floor in front of the intake)
    static final double FLOWER_DRIVE_TIMEOUT  = 4.0;  // a normal drive to a FLOWER/GARDEN, or back to SHOOT
    static final double AROUND_DRIVE_TIMEOUT  = 9.0;  // the long drive AROUND the HIVE to the other SHOOT spot
    static final double FLOWER_ARM_UP_AFTER_IN = 8.0; // the arm only goes UP once the robot has backed this far out
    static final double ARM_SWIPE_RANGE_IN    = 40.0; // starting closer to a FLOWER than this: the arm waits until the robot faces it
    static final double ARM_DOWN_WITHIN_IN    = 30.0; // ...and, on a long drive AROUND the HIVE to a FLOWER, until it is this close to the spot in front of it
    static final double INTAKE_AFTER_SEC      = 2.0;  // the intake keeps running this long after leaving, to seat the balls

    // ---- When to give up and park ----
    // It leaves for PARK when: 30 s - time now  <  (distance to PARK / PARK_SPEED_IN_S) + PARK_MARGIN_SEC.
    // These are guesses until the real park drive has been timed.
    static final double AUTO_SEC          = 30.0;
    static final double PARK_SPEED_IN_S   = 25.0; // a careful guess of its average speed on the park drive
    static final double PARK_MARGIN_SEC   = 1.5;
    static final double PARK_MARGIN_SHOOTING_SEC = 0.5;  // smaller margin while balls are actually leaving: don't cut a volley short for nothing
    static final double PARK_BACKOUT_SEC  = 1.0;  // extra, when its nose is against a FLOWER or wall

    // Shown on the Driver Hub, so you can SEE that the robot is running this file and not an older build.
    static final String CODE_VERSION = "Nov 14 v2 - NO LIMELIGHT in auto, shoots STRAIGHT ahead (no turn)";
    // ===================================================

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Pose start;
    private Spot spot;                          // the SHOOT spot in use right now
    private Pickup job = null;                  // the FLOWER/GARDEN trip in progress (null = none)
    private int nextJob = 0;
    private Pose approach;                      // in front of the current FLOWER/GARDEN, facing it
    private double faceRad;

    private Follower follower;
    private Flywheel flywheel;
    private Battery battery;
    private Stopper stopper;
    private DcMotorEx intake;
    private ServoImplEx flowerArm;

    private enum Step { DRIVE_TO_SHOOT, AIM, SHOOT, TO_PICKUP, DOCK, COLLECT, PARK, DONE }
    private Step step = Step.DRIVE_TO_SHOOT;
    private final ElapsedTime stepTimer = new ElapsedTime();
    private final ElapsedTime autoTimer = new ElapsedTime();
    private int volley = 1;                     // 1 = the preloads, 2+ = collected pollen
    private double driveLimit = DRIVE_TIMEOUT;
    private double pickupLimit = FLOWER_DRIVE_TIMEOUT;
    private String note = "";                   // why it gave up on something

    // Aim
    private double holdHeading;                 // radians: the heading it is holding at SHOOT
    private final ElapsedTime onTarget = new ElapsedTime();
    private boolean wasOnTarget = false;
    private String aimText = "-";

    // Shooting
    private boolean flywheelOn = false;
    private int lastBalls = 0;
    private final ElapsedTime sinceBall = new ElapsedTime();
    private String shootReason = "";

    // Pickup
    private boolean armDown = false;
    private boolean armWaits = false;           // true = don't drop the arm until the robot faces the FLOWER and is nearly there
    private Pose dockedAt = null;               // where the robot was while its arm was under the FLOWER
    private final ElapsedTime slowTimer = new ElapsedTime();
    private boolean wasSlow = false;
    private String pickupText = "-";

    @Override
    public void runOpMode() {
        spots.clear();
        plan.clear();
        settings();                                  // this position's numbers
        start = poseFactory.of(startX, startY, startHeading);
        spot = spots.get(0);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        follower = Constants.create(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        battery = new Battery(hardwareMap);
        stopper = new Stopper(hardwareMap);          // lights RED

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flowerArm = hardwareMap.get(ServoImplEx.class, AxonTeleOp.FLOWER_ARM_NAME);
        flowerArm.setPwmRange(new PwmControl.PwmRange(500, 2500));
        setArm(false);                               // stowed, inside 18 in

        follower.setPose(start);
        telemetry.setMsTransmissionInterval(50);

        StringBuilder planText = new StringBuilder(title + ": shoot 4 preloads");
        for (Pickup p : plan) planText.append(", ").append(p.name);
        if (park) planText.append(", then park");

        // ---- INIT: show the checks, don't move ----
        while (!isStarted() && !isStopRequested()) {
            follower.update();                       // reads the Pinpoint (motors stay off)
            battery.update();
            telemetry.addLine(planText.toString());
            telemetry.addData("Aim", "the Limelight is NOT used in auto. First volley: %s", Math.abs(spots.get(0).aimDeg - spots.get(0).headingDeg) < 0.05
                    ? "STRAIGHT ahead, no turn" : String.format("turns to heading %.1f deg", spots.get(0).aimDeg));
            telemetry.addData("Code version", CODE_VERSION);
            telemetry.addData("Pose", poseText());
            telemetry.addData("Battery", "%.2f V %s", battery.volts(), battery.volts() < 12.5 ? " <- CHARGE ME" : "");
            telemetry.update();
        }
        if (isStopRequested()) return;

        // ---- START ----
        autoTimer.reset();
        follower.setPose(start);
        stopper.setOpen(false);
        flywheelOn = true;                           // spin up while driving
        holdHeading = Math.toRadians(spot.aimDeg);
        Pose first = spotPose();
        follower.follow(Paths.line(start, first).linear(start, first));
        driveLimit = DRIVE_TIMEOUT;
        beginStep(Step.DRIVE_TO_SHOOT);

        while (opModeIsActive()) {
            battery.update();

            // Out of time for anything else: drop it and park.
            if (park && step != Step.PARK && step != Step.DONE && autoTimer.seconds() > AUTO_SEC - parkNeedsSec()) {
                note = "ran out of time during " + step + (job != null ? " (" + jobName() + ")" : "") + " -> parked";
                goPark();
            }

            switch (step) {
                case DRIVE_TO_SHOOT: {
                    Pose target = spotPose();
                    if (stepTimer.seconds() > INTAKE_AFTER_SEC) intake.setPower(0.0);
                    boolean arrived = follower.atParametricEnd()
                            && follower.pose().distance(target) < SETTLE_DIST_IN
                            && speed() < SETTLE_SPEED_IN_S;
                    if (arrived || stepTimer.seconds() > driveLimit) {
                        intake.setPower(0.0);
                        job = null;
                        follower.hold(target);           // stay here, facing the CELL, while shooting
                        wasOnTarget = false;
                        beginStep(Step.AIM);
                    }
                    break;
                }
                case AIM: {
                    boolean aimed = updateAim();
                    boolean atSpeed = flywheel.atSpeed();
                    boolean spinupOver = autoTimer.seconds() > SPINUP_TIMEOUT;
                    boolean aimOver = stepTimer.seconds() > AIM_TIMEOUT;

                    boolean aimOk = aimed || aimOver;
                    if (aimOk && (atSpeed || spinupOver)) {
                        shootReason = "volley " + volley + ": "
                                + (aimed ? "aimed" : "aim timed out")
                                + (atSpeed ? ", at speed" : ", flywheel NOT at speed (timed out)");
                        flywheel.resetBallLog();
                        lastBalls = 0;
                        sinceBall.reset();
                        stopper.setOpen(true);           // lights GREEN
                        intake.setPower(1.0);            // same as holding Square
                        beginStep(Step.SHOOT);
                    }
                    break;
                }
                case SHOOT: {
                    updateAim();                         // (only refreshes the "Aim" line: follower.hold keeps it facing the CELL)
                    intake.setPower(1.0);
                    int balls = flywheel.ballsLogged();
                    if (balls != lastBalls) { lastBalls = balls; sinceBall.reset(); }
                    boolean allFour = balls >= 4 && sinceBall.seconds() > FEED_AFTER_4_SEC;
                    boolean empty = volley > 1 && sinceBall.seconds() > FEED_QUIET_SEC;   // it may have collected fewer than 4
                    if (allFour || empty || stepTimer.seconds() > FEED_MAX_SEC) {
                        intake.setPower(0.0);
                        stopper.setOpen(false);          // lights RED
                        if (nextJob < plan.size()) {
                            beginPickup(plan.get(nextJob++));   // flywheel keeps spinning
                        } else {
                            goPark();
                        }
                    }
                    break;
                }
                case TO_PICKUP: {
                    intake.setPower(1.0);
                    Pose p = follower.pose();
                    double headingError = Math.abs(Angle.normalizeSigned(faceRad - p.heading()));
                    if (job.arm && !armDown && (!armWaits
                            || (headingError < Math.toRadians(35) && p.distance(approach) < ARM_DOWN_WITHIN_IN))) setArm(true);
                    boolean lined = p.distance(approach) < 3.0 && headingError < Math.toRadians(8);
                    if (lined || stepTimer.seconds() > pickupLimit) {
                        if (job.arm) setArm(true);
                        wasSlow = false;
                        creep(FLOWER_CREEP_POWER);
                        pickupText = jobName() + ": creeping in";
                        beginStep(Step.DOCK);
                    }
                    break;
                }
                case DOCK: {
                    intake.setPower(1.0);
                    creep(FLOWER_CREEP_POWER);
                    boolean slow = stepTimer.seconds() > 0.4 && speed() < FLOWER_STOPPED_IN_S;
                    if (slow && !wasSlow) slowTimer.reset();
                    wasSlow = slow;
                    boolean against = slow && slowTimer.seconds() > FLOWER_STOPPED_SEC;
                    if (against || stepTimer.seconds() > FLOWER_DOCK_MAX_SEC) {
                        dockedAt = follower.pose();
                        pickupText = String.format("%s: %s at x %.1f  y %.1f", jobName(),
                                against ? "against it" : "NEVER STOPPED (timed out)", dockedAt.x(), dockedAt.y());
                        beginStep(Step.COLLECT);
                    }
                    break;
                }
                case COLLECT: {
                    intake.setPower(1.0);
                    creep(FLOWER_HOLD_POWER);
                    if (stepTimer.seconds() > (job.arm ? FLOWER_COLLECT_SEC : GARDEN_COLLECT_SEC)) {
                        volley++;
                        if (job.spot != spot) {          // from now on it shoots from a different spot
                            spot = job.spot;
                            holdHeading = Math.toRadians(spot.aimDeg);
                        }
                        Pose here = follower.pose();
                        Pose target = spotPose();
                        // The first bend point is straight behind the robot, so it leaves backing straight out.
                        // If it has to turn right around on the way, that point is a foot further out, so it is
                        // well clear of the FLOWER before its corners start swinging.
                        boolean bigTurn = Math.abs(Angle.normalizeSigned(target.heading() - here.heading())) > Math.toRadians(100);
                        Pose[] pts = new Pose[3 + job.around.length / 2];
                        pts[0] = here;
                        pts[1] = bigTurn
                                ? new Pose(approach.x() - 12 * Math.cos(faceRad), approach.y() - 12 * Math.sin(faceRad), faceRad)
                                : approach;
                        for (int i = 0; i < job.around.length / 2; i++) {
                            pts[2 + i] = new Pose(job.around[2 * i], job.around[2 * i + 1], here.heading());
                        }
                        pts[pts.length - 1] = target;
                        follower.follow(Paths.curve(pts).heading(turnPlan(here, target, true)));
                        driveLimit = job.around.length > 0 ? AROUND_DRIVE_TIMEOUT : FLOWER_DRIVE_TIMEOUT;
                        beginStep(Step.DRIVE_TO_SHOOT);
                    }
                    break;
                }
                case PARK: {
                    if (follower.atParametricEnd() || stepTimer.seconds() > PARK_TIMEOUT) {
                        follower.hold(new Pose(parkX, parkY, follower.pose().heading()));
                        beginStep(Step.DONE);
                    }
                    break;
                }
                case DONE:
                    break;
            }

            // The arm comes UP by itself once the robot has backed clear of the FLOWER.
            if (armDown && !noseAtWall()
                    && (dockedAt == null || follower.pose().distance(dockedAt) > FLOWER_ARM_UP_AFTER_IN)) {
                setArm(false);
                dockedAt = null;
            }

            flywheel.update(flywheelOn, AxonTeleOp.SHOOT_RPM, battery);
            follower.update();

            telemetry.addData("Auto", title);
            telemetry.addData("Code version", CODE_VERSION);
            telemetry.addData("Step", "%s  (%.1f s in step, %.1f s total)", step, stepTimer.seconds(), autoTimer.seconds());
            telemetry.addData("Pose", poseText());
            telemetry.addData("Aim", aimText);
            telemetry.addData("Flywheel RPM", "%.0f / %.0f  (power %.2f) %s", flywheel.rpm(), AxonTeleOp.SHOOT_RPM,
                    flywheel.power(), flywheel.atSpeed() ? "AT SPEED" : "");
            telemetry.addData("Shot", shootReason.isEmpty() ? "-" : shootReason);
            telemetry.addData("Ball speeds", flywheel.ballLog());
            if (!plan.isEmpty()) telemetry.addData("Pickup", "%s | arm %s", pickupText, armDown ? "DOWN" : "UP");
            if (!note.isEmpty()) telemetry.addData("Note", note);
            telemetry.addData("Stopper", stopper.status());
            telemetry.addData("Battery", "%.2f V", battery.volts());
            telemetry.update();
        }

        flywheel.stop();
        intake.setPower(0.0);
    }

    private void beginStep(Step s) {
        step = s;
        stepTimer.reset();
    }

    private void setArm(boolean down) {
        armDown = down;
        flowerArm.setPosition(down ? AxonTeleOp.ARM_DOWN : AxonTeleOp.ARM_UP);
    }

    /** The SHOOT spot in use, on the heading that faces its CELL. */
    private Pose spotPose() {
        return new Pose(spot.x, spot.y, holdHeading);
    }

    /** "FLOWER 1 of 3" */
    private String jobName() {
        return job.name + " (" + (plan.indexOf(job) + 1) + " of " + plan.size() + ")";
    }

    /** True while its nose is at (or heading into) a FLOWER or GARDEN. */
    private boolean noseAtWall() {
        return step == Step.TO_PICKUP || step == Step.DOCK || step == Step.COLLECT;
    }

    /**
     * How the robot turns during a drive.
     *   Small turns (up to 100 degrees): spread evenly over the whole drive.
     *   Big turns (it has to face the other way): it does not turn at the very start or the very
     *     end of the drive, only in the middle. At the start it is next to something (a FLOWER, a
     *     wall, the centre line of the field) and at the end it is arriving next to something, and a
     *     turning robot swings its corners out 4 in further than a straight one.
     *       leaving a FLOWER or wall : straight for the first 25%, turning until 70%
     *       any other big turn       : straight for the first 35%, turning until 85%
     */
    private static Interpolator turnPlan(Pose from, Pose to, boolean leavingWall) {
        double turn = Math.abs(Angle.normalizeSigned(to.heading() - from.heading()));
        if (turn <= Math.toRadians(100)) return Interpolator.linear(from, to);
        double begin = leavingWall ? 0.25 : 0.35, end = leavingWall ? 0.70 : 0.85;
        return Interpolator.piecewise()
                .until(begin, Interpolator.constant(from))
                .until(end, Interpolator.linear(from, to))
                .until(1.0, Interpolator.constant(to));
    }

    /** Start the trip to a FLOWER or GARDEN. */
    private void beginPickup(Pickup p) {
        job = p;
        faceRad = Math.toRadians(p.faceDeg);
        double standoff = p.arm ? FLOWER_STANDOFF_IN : GARDEN_STANDOFF_IN;
        double nx = Math.cos(faceRad), ny = Math.sin(faceRad);     // points INTO the wall
        approach = new Pose(p.x - standoff * nx, p.y - standoff * ny, faceRad);

        Pose here = follower.pose();
        // Close to a FLOWER the arm stays up until the robot faces it, so it can't swipe the FLOWER while turning.
        // On a long drive around the HIVE it also stays up, until the robot is nearly in front of the FLOWER.
        armWaits = Math.hypot(p.x - here.x(), p.y - here.y()) < ARM_SWIPE_RANGE_IN || p.via.length > 0;
        if (p.arm && !armWaits) setArm(true);
        intake.setPower(1.0);
        pickupLimit = p.via.length > 0 ? AROUND_DRIVE_TIMEOUT : FLOWER_DRIVE_TIMEOUT;

        // A long way along the wall: bend the drive so it swings wide of the HIVE frame and arrives
        // sliding along the wall. The bend point is 60% of the way back along the wall, 4 in further out.
        double alongWall = (here.x() - approach.x()) * -ny + (here.y() - approach.y()) * nx;
        if (p.via.length > 0) {
            // This position's file says exactly how to get there (the HIVE is in the way).
            Pose[] pts = new Pose[2 + p.via.length / 2];
            pts[0] = here;
            for (int i = 0; i < p.via.length / 2; i++) pts[1 + i] = new Pose(p.via[2 * i], p.via[2 * i + 1], here.heading());
            pts[pts.length - 1] = approach;
            follower.follow(Paths.curve(pts).heading(turnPlan(here, approach, false)));
        } else if (Math.abs(alongWall) > 20) {
            Pose bend = new Pose(approach.x() - ny * 0.6 * alongWall - 4 * nx,
                    approach.y() + nx * 0.6 * alongWall - 4 * ny, faceRad);
            follower.follow(Paths.curve(here, bend, approach).heading(turnPlan(here, approach, false)));
        } else {
            follower.follow(Paths.line(here, approach).heading(turnPlan(here, approach, false)));
        }
        pickupText = jobName() + ": driving to it";
        beginStep(Step.TO_PICKUP);
    }

    /** Seconds it needs, from where it is now, to get to PARK. */
    private double parkNeedsSec() {
        Pose here = follower.pose();
        double sec = Math.hypot(parkX - here.x(), parkY - here.y()) / PARK_SPEED_IN_S
                + (step == Step.SHOOT ? PARK_MARGIN_SHOOTING_SEC : PARK_MARGIN_SEC);
        if (noseAtWall()) sec += PARK_BACKOUT_SEC;
        return sec;
    }

    /** Everything off, then drive to PARK (or stop right here if this position doesn't park). */
    private void goPark() {
        intake.setPower(0.0);
        stopper.setOpen(false);                      // lights RED
        flywheelOn = false;
        if (!park) {
            follower.hold(follower.pose());
            beginStep(Step.DONE);
            return;
        }
        Pose here = follower.pose();
        double spotHeading = Math.toRadians(spot.headingDeg);
        // Keeps facing the way it shot. (If it gave up half way through a turn, it finishes the turn.)
        // (Facing exactly the other way is just as good: it is still side-on to the alliance wall.)
        double offSpot = Math.abs(Angle.normalizeSigned(here.heading() - spotHeading));
        boolean sideOn = offSpot < Math.toRadians(15) || offSpot > Math.toRadians(165);
        Pose end = new Pose(parkX, parkY, sideOn ? here.heading() : spotHeading);

        List<Pose> pts = new ArrayList<>();
        pts.add(here);
        if (step == Step.DOCK || step == Step.COLLECT) {
            dockedAt = here;
            pts.add(approach);                       // nose is against it: back straight out first
        }
        // A bend point, if one is needed from here. It is only used while the robot is still
        // further from PARK than the bend point is (otherwise the bend would send it backwards).
        double viaX = 0, viaY = 0;
        boolean via = false;
        if (job != null && job.hasLateVia) { via = true; viaX = job.lateViaX; viaY = job.lateViaY; }
        else if (spot.parkBends)           { via = true; viaX = spot.parkViaX; viaY = spot.parkViaY; }
        if (via && Math.hypot(parkX - here.x(), parkY - here.y()) > Math.hypot(parkX - viaX, parkY - viaY)) {
            pts.add(new Pose(viaX, viaY, here.heading()));
        }
        pts.add(end);
        boolean leavingWall = step == Step.DOCK || step == Step.COLLECT;
        follower.follow(pts.size() == 2
                ? Paths.line(here, end).heading(turnPlan(here, end, leavingWall))
                : Paths.curve(pts.toArray(new Pose[0])).heading(turnPlan(here, end, leavingWall)));
        beginStep(Step.PARK);
    }

    /**
     * Drives slowly straight at the FLOWER/GARDEN with the wheels under direct power (not a path),
     * so it can lean on it without the path follower fighting to reach an exact spot.
     * It still steers: turns to keep facing it, and slides sideways to stay lined up with it.
     */
    private void creep(double forwardPower) {
        Pose p = follower.pose();
        double headingError = Angle.normalizeSigned(faceRad - p.heading());                 // + = must turn LEFT
        double leftError = -(job.x - p.x()) * Math.sin(p.heading()) + (job.y - p.y()) * Math.cos(p.heading());   // + = it is to the robot's LEFT (inches)
        double turn = clamp(0.8 * headingError, 0.25);
        double strafe = clamp(0.04 * leftError, 0.15);
        follower.manual(forwardPower, strafe, turn);
    }

    private static double clamp(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }

    /** Robot speed in inches per second. */
    private double speed() {
        return Math.hypot(follower.velocity().vx, follower.velocity().vy);
    }

    /**
     * Facing the CELL, WITHOUT the camera. The heading comes from the aimAt(...) line of the SHOOT
     * spot in use, and follower.hold(...) turns the robot to it with the Pinpoint.
     * Returns true once it has been on that heading, nearly still, for AxonTeleOp.AIM_SETTLE_SEC.
     */
    private boolean updateAim() {
        double errorDeg = Math.toDegrees(Angle.normalizeSigned(holdHeading - follower.pose().heading()));   // + = it still has to turn LEFT
        boolean still = Math.abs(Math.toDegrees(follower.velocity().omega)) < 20 && speed() < SETTLE_SPEED_IN_S;
        boolean onNow = still && Math.abs(errorDeg) < AxonTeleOp.AIM_TOLERANCE;
        if (onNow && !wasOnTarget) onTarget.reset();
        wasOnTarget = onNow;
        boolean locked = onNow && onTarget.seconds() >= AxonTeleOp.AIM_SETTLE_SEC;
        aimText = String.format("%.1f deg off its shooting heading (%.1f) %s - no camera", errorDeg,
                Math.toDegrees(holdHeading), locked ? "(LOCKED)" : "(turning)");
        return locked;
    }

    private String poseText() {
        Pose p = follower.pose();
        return String.format("x %.1f  y %.1f  heading %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}