package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import java.util.Locale;

/*
 * BioBuzz TeleOp (V5).
 *
 * CONTROLS (gamepad 1)
 *   Left stick        : drive / strafe        Right stick L/R : turn
 *   HOLD Cross        : chassis auto-aim (turns the ROBOT to the HIVE)
 *   HOLD Square       : intake IN 100%        HOLD Circle     : intake OUT 100%
 *   R1                : flywheel ON           D-pad DOWN      : flywheel OFF
 *   R2 (right trigger): Flower ramp DOWN      L2 (left trigger): Flower ramp UP
 *   D-pad UP          : stopper OPEN / CLOSED (lights GREEN when open, RED when closed)
 *
 * TURRET: no button. From START it locks onto the RED HIVE by itself (Limelight + Pinpoint, see
 * ZackV5TurretAim), never past 90 deg either side, and goes back to CENTER when the HIVE is past 90.
 *
 * !! BEFORE INIT: turret at CENTER (outtake facing the flower intake ramp) and the robot STILL.
 * !! The turret encoder (0 deg) and the Pinpoint both zero at INIT.
 */
@TeleOp(name = "BioBuzz TeleOp", group = "Drive")
public class BioWillBuzzTeleOp extends OpMode {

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

    static final double AIM_OFFSET_DEG = 0.0;     // chassis aim (Cross): + if shots land LEFT, - if RIGHT

    static final double RGB_RED   = 0.309;
    static final double RGB_GREEN = 0.489;

    // ======================= TURRET =======================
    // Ticks per degree (6.306) and the +/-90 deg limit live in ZackV5Robot; the aim gains in ZackV5TurretAim.
    static final ZackV5HiveTarget.Alliance TURRET_HIVE = ZackV5HiveTarget.Alliance.RED;   // RED for now
    // ========================================================

    private Mecanum drivetrain;
    private DcMotorEx intake;
    private DcMotorEx intake2;
    private DcMotorEx outtake;
    private DcMotorEx outtake2;
    private DcMotorEx turret;

    private ServoImplEx armLeft;
    private ServoImplEx armRight;
    private ServoImplEx stopper;
    private Servo rgbLight;
    private Servo rgbLight2;

    private HiveTarget hive;          // chassis aim (Cross), V2 style
    private AimController aim;
    private Battery battery;

    // Turret auto-aim (always on)
    private ZackV5HiveTarget turretHive;
    private ZackV5TurretAim turretAim;
    private PinpointLocalizer pinpoint;

    private double armTargetTravel = 1.0; // Starts UP (1.0)
    private boolean wasStopperOpen = false;
    private boolean prevDpadUp = false;
    private boolean isOuttakeOn = false;

    @Override
    public void init() {
        // Read all hub sensors in one bulk read per loop for performance
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);

        // Motors
        intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        intake.setDirection(INTAKE_DIR);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake2 = hardwareMap.get(DcMotorEx.class, INTAKE2_NAME);
        intake2.setDirection(INTAKE2_DIR);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        outtake = hardwareMap.get(DcMotorEx.class, OUTTAKE_NAME);
        outtake.setDirection(OUTTAKE_DIR);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        outtake2 = hardwareMap.tryGet(DcMotorEx.class, OUTTAKE2_NAME);
        if (outtake2 != null) {
            outtake2.setDirection(OUTTAKE2_DIR);
            outtake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        turret = hardwareMap.get(DcMotorEx.class, TURRET_NAME);
        turret.setDirection(TURRET_DIR);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);   // 0 deg = CENTER: turret must be at CENTER now
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Servos
        armLeft = hardwareMap.get(ServoImplEx.class, ARM_LEFT_NAME);
        armLeft.setPwmRange(new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US));

        armRight = hardwareMap.get(ServoImplEx.class, ARM_RIGHT_NAME);
        armRight.setPwmRange(new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US));

        stopper = hardwareMap.get(ServoImplEx.class, STOPPER_NAME);
        stopper.setPwmRange(new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US));

        rgbLight = hardwareMap.tryGet(Servo.class, RGB_LIGHT_NAME);
        rgbLight2 = hardwareMap.tryGet(Servo.class, RGB_LIGHT2_NAME);

        battery = new Battery(hardwareMap);

        telemetry.setMsTransmissionInterval(50);

        // Initialize Limelight Vision & Aim Controller (chassis aim, Cross)
        hive = new HiveTarget(hardwareMap, LIMELIGHT_NAME);
        aim = new AimController(hardwareMap);

        // Turret auto-aim: Pinpoint (robot must be STILL now) + Limelight, RED HIVE
        pinpoint = ZackV5Constants.createLocalizer(hardwareMap);
        pinpoint.setPose(Pose.zero());
        turretHive = new ZackV5HiveTarget(hardwareMap, LIMELIGHT_NAME);
        turretHive.setAlliance(TURRET_HIVE);
        turretAim = new ZackV5TurretAim();
    }

    @Override
    public void init_loop() {
        hive.update();
        aim.update();
        battery.update();

        telemetry.addLine("Turret at CENTER and robot STILL? (both zero at INIT)");
        telemetry.addData("Limelight sees", hive.seenThisFrame()
                ? hive.clusterName() + (hive.distanceIn() > 0 ? String.format(Locale.US, " at %.0f in", hive.distanceIn()) : " (no distance)")
                : "nothing");
        telemetry.addData("Cells", hive.cells());
        telemetry.addData("Battery", String.format(Locale.US, "%.2f V", battery.volts()));
        telemetry.update();
    }

    @Override
    public void start() {
        aim.resetHeading();
        stopper.setPosition(STOPPER_CLOSED);
        setRamp(armTargetTravel);
        isOuttakeOn = false;

        if (rgbLight != null) rgbLight.setPosition(RGB_RED);
        if (rgbLight2 != null) rgbLight2.setPosition(RGB_RED);
    }

    @Override
    public void loop() {
        aim.update();
        battery.update();
        hive.update();
        pinpoint.update();
        turretHive.update();

        double forward = -gamepad1.left_stick_y;
        double strafe  = -gamepad1.left_stick_x;
        double turn    = -gamepad1.right_stick_x;

        // ---- Chassis auto-aim (hold Cross) ----
        if (gamepad1.cross) {
            if (hive.seenThisFrame()) {
                aim.cameraUpdate(hive.aimErrorDeg() + AIM_OFFSET_DEG, hive.frameAgeMs());
            }
            if (aim.hasAim()) {
                turn = aim.turnPower(battery);
            }
        } else {
            aim.clearTarget();
        }

        drivetrain.drive(new DrivePowers(forward, strafe, turn), true);

        // ---- Turret auto-aim (always on): RED HIVE, never past +/-90, CENTER when the HIVE is past 90 ----
        double turretDeg   = turret.getCurrentPosition() / ZackV5Robot.TURRET_TICKS_PER_DEG;
        double turretRate  = turret.getVelocity() / ZackV5Robot.TURRET_TICKS_PER_DEG;
        double turretPower = turretAim.update(pinpoint.pose(), turretDeg, turretRate, turretHive, battery.scale());
        if (turretDeg >= ZackV5Robot.TURRET_LIMIT_DEG && turretPower > 0) turretPower = 0;    // never past 90 LEFT
        if (turretDeg <= -ZackV5Robot.TURRET_LIMIT_DEG && turretPower < 0) turretPower = 0;   // never past 90 RIGHT
        turret.setPower(turretPower);

        // ---- Intake controls (Square in, Circle out) ----
        if (gamepad1.square) {
            intake.setPower(1.0);
            intake2.setPower(1.0);
        } else if (gamepad1.circle) {
            intake.setPower(-1.0);
            intake2.setPower(-1.0);
        } else {
            intake.setPower(0.0);
            intake2.setPower(0.0);
        }

        // ---- Outtake controls (Right Bumper ON, D-pad DOWN OFF) ----
        if (gamepad1.right_bumper) {
            isOuttakeOn = true;
        } else if (gamepad1.dpad_down) {
            isOuttakeOn = false;
        }

        double outtakePower = isOuttakeOn ? 1.0 : 0.0;
        outtake.setPower(outtakePower);
        if (outtake2 != null) {
            outtake2.setPower(outtakePower);
        }

        // ---- Flower Arm / Ramp controls (R2 down, L2 up) ----
        if (gamepad1.right_trigger > 0.5) {
            armTargetTravel = 0.0; // DOWN
        } else if (gamepad1.left_trigger > 0.5) {
            armTargetTravel = 1.0; // UP
        }
        setRamp(armTargetTravel);

        // ---- Stopper toggle with edge detection (D-pad UP) ----
        if (gamepad1.dpad_up && !prevDpadUp) {
            wasStopperOpen = !wasStopperOpen;
            stopper.setPosition(wasStopperOpen ? STOPPER_OPEN : STOPPER_CLOSED);
        }
        prevDpadUp = gamepad1.dpad_up;

        // ---- Update RGB Lights during TeleOp ----
        if (rgbLight != null) {
            rgbLight.setPosition(wasStopperOpen ? RGB_GREEN : RGB_RED);
        }
        if (rgbLight2 != null) {
            rgbLight2.setPosition(wasStopperOpen ? RGB_GREEN : RGB_RED);
        }

        // ---- Telemetry Display ----
        telemetry.addData("Outtake", isOuttakeOn ? "RUNNING (D-pad Down to stop)" : "OFF (R1 to start)");
        telemetry.addData("Turret", String.format(Locale.US, "%s | %+.0f deg", turretAim.state(), turretDeg));
        telemetry.addData("Target", hive.hasTarget()
                ? String.format(Locale.US, "%s | %d tags | %.0f in", hive.clusterName(), hive.tagsSeen(), hive.distanceIn())
                : "NO UPWARD CELL in view");
        telemetry.addData("Aim", gamepad1.cross
                ? (aim.hasAim() ? String.format(Locale.US, "%s  %.1f deg off", aim.isLocked() ? "LOCKED" : "turning...", aim.error()) : "no tag in view")
                : "hold Cross to aim");
        telemetry.addData("Battery", String.format(Locale.US, "%.2f V %s", battery.volts(), battery.volts() < 12.0 ? " <- LOW, CHARGE" : ""));
        telemetry.update();
    }

    /** Helper method to move mirrored ramp servos together smoothly */
    private void setRamp(double travel) {
        travel = Math.max(0.0, Math.min(1.0, travel));
        if (armLeft != null) {
            armLeft.setPosition(ARM_LEFT_DOWN + travel * (ARM_LEFT_UP - ARM_LEFT_DOWN));
        }
        if (armRight != null) {
            armRight.setPosition(ARM_RIGHT_DOWN + travel * (ARM_RIGHT_UP - ARM_RIGHT_DOWN));
        }
    }
}