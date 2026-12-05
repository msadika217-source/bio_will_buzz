package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.List;

/*
 * ZackV5Robot - every piece of hardware on the BIOBUZZ V5 robot, in one place.
 * NOT an OpMode. Every V5 OpMode makes one of these:   robot = new ZackV5Robot(hardwareMap);
 * and calls robot.update() ONCE at the start of every loop.
 *
 * DRIVE AND PINPOINT ARE PEDRO PATHING: the 4 drive motors are a Pedro Mecanum (robot.drivetrain) and
 * the Pinpoint is a Pedro PinpointLocalizer (robot.localizer), both built from ZackV5Constants.java.
 * Their names, directions and pod settings live ONLY in ZackV5Constants, so Pedro's tuners, the paths
 * and this class can never disagree.
 * The rest of the robot (intake, flywheel, turret, arms, stopper, lights) is set up here.
 *
 * What it does:
 *   - finds every motor, servo and the Pinpoint by its EXACT config name
 *   - turns on MANUAL bulk caching on BOTH hubs; update() clears the cache once per loop
 *   - resets every motor encoder to 0 and the Pinpoint pose to (0, 0, 0) when it is made
 *     (the turret MUST start each match at its known starting angle: this reset is what "0 degrees" means)
 *   - reads every motor's current, one motor per loop (a current read is a separate, slow trip
 *     to the hub, so reading all 9 every loop would slow the loop by ~20 ms)
 *   - addTelemetry() shows every encoder, every current, every servo position and the Pedro pose
 *
 * It does NOT move any servo when it starts. The arm, stopper and light positions are not
 * measured yet (TO MEASURE), so the servos stay limp until an OpMode commands them.
 *
 * A name that is not in the config is listed as MISSING on the Driver Hub instead of crashing,
 * so a typo shows up as a line you can read. "outtake2" is optional and never listed as missing.
 */
public class ZackV5Robot {

    // ======================= HARDWARE NAMES (case-sensitive, from the saved config) =======================
    // Drive motors and the Pinpoint: names are in ZackV5Constants (drivetrainConfig / localizerConfig).
    // Expansion Hub motors
    public static final String INTAKE   = "intake";         // port 0  } both drive ONE shared rod:
    public static final String INTAKE2  = "intake2";        // port 1  } always the same power, same way
    public static final String OUTTAKE  = "outtake";        // port 2  flywheel; its encoder is the speed reading
    public static final String OUTTAKE2 = "outtake2";       // OPTIONAL second flywheel motor (may be added later)
    public static final String TURRET   = "turret";         // port 3  NO HARD STOP - software limits only
    // Servos
    public static final String RGB_LIGHT  = "rgbLight";     // Control Hub servo 0
    public static final String ARM_RIGHT  = "AxonRight";    // Control Hub servo 1
    public static final String RGB_LIGHT2 = "rgblight2";    // Expansion Hub servo 0
    public static final String ARM_LEFT   = "AxonLeft";     // Expansion Hub servo 2
    public static final String STOPPER    = "stopper";      // Expansion Hub servo 5
    // Other
    public static final String LIMELIGHT = "limelight";     // Ethernet, Limelight 3A (used later, by HiveTarget)

    // ======================= DIRECTIONS - CONFIRM with "zack v5 motor check" =======================
    // (Drive directions are in ZackV5Constants.drivetrainConfig.)
    public static final DcMotorSimple.Direction INTAKE_DIR   = DcMotorSimple.Direction.REVERSE;  // Dec 4 ZackIntakeOuttakeTest
    public static final DcMotorSimple.Direction INTAKE2_DIR  = DcMotorSimple.Direction.REVERSE;  // Dec 4 - was backwards; turns the rod the SAME way as intake
    public static final DcMotorSimple.Direction OUTTAKE_DIR  = DcMotorSimple.Direction.REVERSE;  // Dec 4 ZackIntakeOuttakeTest
    public static final DcMotorSimple.Direction OUTTAKE2_DIR = DcMotorSimple.Direction.FORWARD;  // TO CONFIRM (only if outtake2 is fitted)
    public static final DcMotorSimple.Direction TURRET_DIR   = DcMotorSimple.Direction.FORWARD;  // Dec 5 ZackV5TurretFinder: LEFT = encoder UP

    // ======================= TURRET =======================
    // Measured Dec 5 with ZackV5TurretFinder: 90 LEFT = +602 ticks, 90 RIGHT = -533 ticks -> 1135 ticks per 180 deg.
    // 0 deg = CENTER = outtake looking forward, toward the flower intake ramp. + = LEFT (same way as Pedro's heading).
    // NO HARD STOP: the encoder is zeroed at INIT, so the turret MUST be at CENTER when INIT is pressed,
    // or every limit below is shifted by the same amount.
    public static final double TURRET_TICKS_PER_DEG = 6.306;
    public static final double TURRET_LIMIT_DEG     = 90.0;   // never further than this either side

    // ======================= SERVOS =======================
    // Same 500-2500 microsecond range the V2 flower arm (also Axon) used.
    // These numbers ONLY work with this range - change it and every position below is wrong.
    public static final int SERVO_PWM_MIN_US = 500;
    public static final int SERVO_PWM_MAX_US = 2500;

    // Flower ramp - measured Dec 5 with ZackV5ArmFinder (LEFT, RIGHT, then BOTH: trim +0.000).
    // DOWN = CAD 0 deg (tip just above the Flower black base). UP = CAD -115 deg.
    // The servos are mirrored, so AxonRight runs the opposite way. Never use 1 - x: each servo
    // moves between its OWN two numbers. Re-measure if an Axon is remounted, re-splined or reprogrammed.
    public static final double ARM_LEFT_DOWN  = 0.240;
    public static final double ARM_LEFT_UP    = 0.890;
    public static final double ARM_RIGHT_DOWN = 0.740;
    public static final double ARM_RIGHT_UP   = 0.110;

    // Stopper - measured Dec 5 with ZackV5StopperFinder (new V5 mount; V2's 0.100 / 0.450 do NOT apply).
    // CLOSED = arm across the transfer path (Pollen stops on it). OPEN = arm fully clear of the path.
    public static final double STOPPER_CLOSED = 0.630;
    public static final double STOPPER_OPEN   = 0.370;
    // =====================================================================================================

    // Pedro Pathing. null if a drive motor / the Pinpoint is missing from the config (then listed as MISSING).
    public final Mecanum drivetrain;
    public final PinpointLocalizer localizer;
    public final GoBildaPinpointDriver pinpoint;   // the same Pinpoint, only for its raw pod counts on the screen

    // The rest of the hardware. Any of these is null if its name is not in the config.
    public final DcMotorEx frontLeft, frontRight, backLeft, backRight;   // the SAME motor objects Pedro drives
    public final DcMotorEx intake, intake2, outtake, outtake2, turret;
    public final ServoImplEx armLeft, armRight, stopper;
    public final Servo rgbLight, rgbLight2;

    private final List<LynxModule> hubs;
    private final List<String> missing = new ArrayList<>();
    private final List<DcMotorEx> allMotors = new ArrayList<>();
    private final List<String> allMotorNames = new ArrayList<>();
    private final double[] amps = new double[9];
    private int nextAmpRead = 0;

    public ZackV5Robot(HardwareMap hw) {
        hubs = hw.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        if (hubs.size() < 2) missing.add("Expansion Hub (only " + hubs.size() + " hub found)");

        // ---- drive: Pedro Mecanum (sets the directions from ZackV5Constants) ----
        MecanumConfig d = ZackV5Constants.drivetrainConfig;
        frontLeft  = motor(hw, d.frontLeftName.get(),  null, null, true);
        frontRight = motor(hw, d.frontRightName.get(), null, null, true);
        backLeft   = motor(hw, d.backLeftName.get(),   null, null, true);
        backRight  = motor(hw, d.backRightName.get(),  null, null, true);
        boolean driveOk = frontLeft != null && frontRight != null && backLeft != null && backRight != null;
        drivetrain = driveOk ? ZackV5Constants.createDrivetrain(hw) : null;

        // ---- the rest of the motors ----
        intake   = motor(hw, INTAKE,   INTAKE_DIR,   DcMotor.ZeroPowerBehavior.BRAKE, true);
        intake2  = motor(hw, INTAKE2,  INTAKE2_DIR,  DcMotor.ZeroPowerBehavior.BRAKE, true);
        outtake  = motor(hw, OUTTAKE,  OUTTAKE_DIR,  DcMotor.ZeroPowerBehavior.FLOAT, true);  // flywheel coasts down
        outtake2 = motor(hw, OUTTAKE2, OUTTAKE2_DIR, DcMotor.ZeroPowerBehavior.FLOAT, false); // optional
        turret   = motor(hw, TURRET,   TURRET_DIR,   DcMotor.ZeroPowerBehavior.BRAKE, true);

        // ---- servos (not moved) ----
        armLeft  = servo(hw, ARM_LEFT);
        armRight = servo(hw, ARM_RIGHT);
        stopper  = servo(hw, STOPPER);
        rgbLight  = hw.tryGet(Servo.class, RGB_LIGHT);
        rgbLight2 = hw.tryGet(Servo.class, RGB_LIGHT2);
        if (rgbLight == null) missing.add(RGB_LIGHT);
        if (rgbLight2 == null) missing.add(RGB_LIGHT2);

        // ---- Pinpoint: Pedro PinpointLocalizer (pod type, offsets, directions from ZackV5Constants) ----
        String pinpointName = ZackV5Constants.localizerConfig.name.get();
        pinpoint = hw.tryGet(GoBildaPinpointDriver.class, pinpointName);
        if (pinpoint == null) {
            missing.add(pinpointName + " (Pinpoint)");
            localizer = null;
        } else {
            localizer = ZackV5Constants.createLocalizer(hw);   // robot must sit STILL (gyro calibrates)
            localizer.setPose(Pose.zero());
        }
        clearCache();
    }

    /** Call ONCE at the start of every loop: fresh motor readings, fresh Pedro pose, one current read. */
    public void update() {
        clearCache();
        if (localizer != null) localizer.update();
        if (!allMotors.isEmpty()) {
            nextAmpRead %= allMotors.size();
            amps[nextAmpRead] = allMotors.get(nextAmpRead).getCurrent(CurrentUnit.AMPS);
            nextAmpRead++;
        }
    }

    public void clearCache() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
    }

    /** Every motor that was found, and its name, in the same order. */
    public List<DcMotorEx> motors() { return allMotors; }
    public List<String> motorNames() { return allMotorNames; }

    /** The last current read for this motor (refreshed every ~9 loops). 0 if the motor is missing. */
    public double amps(DcMotorEx m) {
        int i = allMotors.indexOf(m);
        return i < 0 ? 0 : amps[i];
    }

    /** Read this motor's current right now (a slow, separate trip to the hub - use for stall checks). */
    public static double readAmpsNow(DcMotorEx m) {
        return m == null ? 0 : m.getCurrent(CurrentUnit.AMPS);
    }

    public List<String> missing() { return missing; }

    /** Pedro's pose (inches, radians). (0, 0, 0) if the Pinpoint is missing. */
    public Pose pose() { return localizer == null ? Pose.zero() : localizer.pose(); }

    /**
     * Flower ramp: 0 = DOWN, 1 = UP, anything between = that far up. Both Axons move together,
     * each between its own measured ends. Nothing moves until this is called (never at init).
     */
    public void setRamp(double travel) {
        travel = Math.max(0, Math.min(1, travel));
        if (armLeft != null) {
            armLeft.setPwmEnable();
            armLeft.setPosition(ARM_LEFT_DOWN + travel * (ARM_LEFT_UP - ARM_LEFT_DOWN));
        }
        if (armRight != null) {
            armRight.setPwmEnable();
            armRight.setPosition(ARM_RIGHT_DOWN + travel * (ARM_RIGHT_UP - ARM_RIGHT_DOWN));
        }
    }
    public void rampDown() { setRamp(0); }
    public void rampUp()   { setRamp(1); }

    /** Both Axons limp (no power). The ramp falls under its own weight. */
    public void rampLimp() {
        if (armLeft != null) armLeft.setPwmDisable();
        if (armRight != null) armRight.setPwmDisable();
    }

    /** Stopper across the path: Pollen waits here, away from the flywheel. Not moved at init. */
    public void stopperClose() {
        if (stopper == null) return;
        stopper.setPwmEnable();
        stopper.setPosition(STOPPER_CLOSED);
    }

    /** Stopper swung clear: Pollen goes to the flywheel. */
    public void stopperOpen() {
        if (stopper == null) return;
        stopper.setPwmEnable();
        stopper.setPosition(STOPPER_OPEN);
    }

    /** Turret angle in degrees from CENTER, + = LEFT. 0 if the turret is missing. */
    public double turretDeg() {
        return turret == null ? 0 : turret.getCurrentPosition() / TURRET_TICKS_PER_DEG;
    }

    /**
     * Turret power, + = turn LEFT. Refuses to push further out once the turret is at +/-TURRET_LIMIT_DEG
     * (it can still come back in). Every turret move goes through here.
     */
    public void setTurretPower(double powerLeft) {
        if (turret == null) return;
        double deg = turretDeg();
        if (deg >= TURRET_LIMIT_DEG && powerLeft > 0) powerLeft = 0;
        if (deg <= -TURRET_LIMIT_DEG && powerLeft < 0) powerLeft = 0;
        turret.setPower(Math.max(-1, Math.min(1, powerLeft)));
    }

    /** Power 0 to every motor. */
    public void stopAll() {
        for (DcMotorEx m : allMotors) m.setPower(0);
    }

    /** Everything on the Driver Hub: missing names, encoders, currents, servos, Pedro pose. */
    public void addTelemetry(Telemetry t) {
        if (!missing.isEmpty()) t.addData("!! MISSING from config", String.join(", ", missing) + "  <- check Configure Robot names");
        t.addData("Drive  enc | A", "%s   %s", motorText("FL", frontLeft), motorText("FR", frontRight));
        t.addData("              ", "%s   %s", motorText("BL", backLeft), motorText("BR", backRight));
        t.addData("Intake enc | A", "%s   %s", motorText("in1", intake), motorText("in2", intake2));
        t.addData("Outtake enc | A", "%s   %s", motorText("out", outtake),
                outtake2 == null ? "out2 not fitted" : motorText("out2", outtake2));
        t.addData("Turret enc | A", motorText("tur", turret));
        if (turret != null) t.addData("Turret angle", "%+.1f deg (+ = LEFT, limit +/-%.0f)", turretDeg(), TURRET_LIMIT_DEG);
        t.addData("Servos", "armL %s | armR %s | stopper %s", servoText(armLeft), servoText(armRight), servoText(stopper));
        t.addData("Lights", "rgbLight %s | rgblight2 %s", servoText(rgbLight), servoText(rgbLight2));
        if (localizer != null) {
            Pose p = pose();
            t.addData("Pedro pose", "x %.1f in  y %.1f in  heading %.1f deg  (rough until the Pinpoint Tuner)",
                    p.x(), p.y(), Math.toDegrees(p.heading()));
            t.addData("Pinpoint raw", "X pod %d  Y pod %d counts | %s", pinpoint.getEncoderX(), pinpoint.getEncoderY(),
                    pinpoint.getDeviceStatus());
        }
    }

    // ---------------------------------------------------------------------------------------------

    /** dir / zero = null: leave them to Pedro (drive motors). */
    private DcMotorEx motor(HardwareMap hw, String name, DcMotorSimple.Direction dir,
                            DcMotor.ZeroPowerBehavior zero, boolean required) {
        DcMotorEx m = hw.tryGet(DcMotorEx.class, name);
        if (m == null) {
            if (required) missing.add(name);
            return null;
        }
        if (dir != null) m.setDirection(dir);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);   // encoder = 0 at init
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);       // plain power; encoder still counts
        if (zero != null) m.setZeroPowerBehavior(zero);
        m.setPower(0);
        allMotors.add(m);
        allMotorNames.add(name);
        return m;
    }

    private ServoImplEx servo(HardwareMap hw, String name) {
        ServoImplEx s = hw.tryGet(ServoImplEx.class, name);
        if (s == null) {
            missing.add(name);
            return null;
        }
        s.setPwmRange(new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US));
        return s;
    }

    private String motorText(String label, DcMotorEx m) {
        if (m == null) return label + " MISSING";
        return String.format("%s %d | %.1fA", label, m.getCurrentPosition(), amps(m));
    }

    private static String servoText(Servo s) {
        if (s == null) return "MISSING";
        double p = s.getPosition();
        return Double.isNaN(p) ? "not set" : String.format("%.3f", p);
    }
}