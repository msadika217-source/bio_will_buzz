package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.drivetrain.DrivePowers;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import java.util.Locale;

@TeleOp(name = "BioWillBuzzTeleOp", group = "Drive")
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

    static final double AIM_OFFSET_DEG = 0.0;

    static final double RGB_RED   = 0.309;
    static final double RGB_GREEN = 0.489;

    // Turret limits & proportional tracking gain
    static final double TURRET_P_GAIN = 0.015;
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

    private HiveTarget hive;
    private AimController aim;
    private Battery battery;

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
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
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

        // Initialize Limelight Vision & Aim Controller
        hive = new HiveTarget(hardwareMap, LIMELIGHT_NAME);
        aim = new AimController(hardwareMap);
    }

    @Override
    public void init_loop() {
        hive.update();
        aim.update();
        battery.update();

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

        double forward = -gamepad1.left_stick_y;
        double strafe  = -gamepad1.left_stick_x;
        double turn    = -gamepad1.right_stick_x;

        // ---- Auto-aim Turret & Drivetrain (hold Cross) ----
        if (gamepad1.cross) {
            if (hive.seenThisFrame()) {
                double errorDeg = hive.aimErrorDeg() + AIM_OFFSET_DEG;
                aim.cameraUpdate(errorDeg, hive.frameAgeMs());

                // Drive turret based on Limelight error using proportional gain
                double turretPower = errorDeg * TURRET_P_GAIN;
                turret.setPower(turretPower);
            } else {
                turret.setPower(0.0);
            }
            if (aim.hasAim()) {
                turn = aim.turnPower(battery);
            }
        } else {
            aim.clearTarget();
            turret.setPower(0.0);
        }

        drivetrain.drive(new DrivePowers(forward, strafe, turn), true);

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