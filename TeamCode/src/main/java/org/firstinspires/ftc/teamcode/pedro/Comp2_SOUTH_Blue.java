package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

@Autonomous(name = "Comp2_SOUTH_Blue", group = "Autonomous")
public class Comp2_SOUTH_Blue extends LinearOpMode {

    private Follower follower;

    // --- Hardware Component Declarations ---
    private DcMotorEx intake, intake2, outtake, outtake2, turret;
    private ServoImplEx armLeft, armRight, stopper;
    private Servo rgbLight, rgbLight2;
    private HiveTarget hive;
    private AimController aim;

    // --- Constants ---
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
    static final double TURRET_P_GAIN = 0.015;
    static final double AIM_OFFSET_DEG = 0.0;

    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75);

    private final Pose shoot = poseFactory.of(81.0249, 7.3282, 82);
    private final Pose sHOOT = poseFactory.of(83.4045, 23.6708, 82);
    private final Pose park = poseFactory.of(138.6673, 24.3019, -179.3457);

    // Autonomous routine incorporating path following, turret aim, and mechanism execution
    public Command autoRoutine() {
        return sequential(
                follow(follower, sHOOT()),
                instant(this::aimTurretToTarget),
                waitMs(300),
                instant(() -> shootOuttake(1.0)),
                waitMs(200),
                instant(this::openStopper),
                waitMs(200),
                instant(this::stopMechanisms),
                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);

        // --- Hardware Mapping ---
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        intake2.setDirection(DcMotorSimple.Direction.REVERSE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        outtake.setDirection(DcMotorSimple.Direction.REVERSE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        outtake2 = hardwareMap.tryGet(DcMotorEx.class, "outtake2");
        if (outtake2 != null) {
            outtake2.setDirection(DcMotorSimple.Direction.FORWARD);
            outtake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setDirection(DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        armLeft = hardwareMap.get(ServoImplEx.class, "AxonLeft");
        armLeft.setPwmRange(new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US));

        armRight = hardwareMap.get(ServoImplEx.class, "AxonRight");
        armRight.setPwmRange(new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US));

        stopper = hardwareMap.get(ServoImplEx.class, "stopper");
        stopper.setPwmRange(new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US));

        rgbLight = hardwareMap.tryGet(Servo.class, "rgbLight");
        rgbLight2 = hardwareMap.tryGet(Servo.class, "rgblight2");

        hive = new HiveTarget(hardwareMap, "limelight");
        aim = new AimController(hardwareMap);
        // ------------------------

        follower.setPose(shoot);
        follower.update();

        aim.resetHeading();
        stopper.setPosition(STOPPER_CLOSED);
        setRamp(1.0);
        if (rgbLight != null) rgbLight.setPosition(RGB_RED);
        if (rgbLight2 != null) rgbLight2.setPosition(RGB_RED);

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            hive.update();
            aim.update();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    // --- Mechanism & Turret Helper Methods ---
    private void aimTurretToTarget() {
        hive.update();
        if (hive.seenThisFrame()) {
            double errorDeg = hive.aimErrorDeg() + AIM_OFFSET_DEG;
            aim.cameraUpdate(errorDeg, hive.frameAgeMs());
            double turretPower = errorDeg * TURRET_P_GAIN;
            if (turret != null) {
                turret.setPower(turretPower);
            }
        } else {
            if (turret != null) {
                turret.setPower(0.0);
            }
        }
    }

    private void runIntake(double power) {
        if (intake != null) intake.setPower(power);
        if (intake2 != null) intake2.setPower(power);
    }

    private void stopIntake() {
        if (intake != null) intake.setPower(0);
        if (intake2 != null) intake2.setPower(0);
    }

    private void shootOuttake(double power) {
        if (outtake != null) outtake.setPower(power);
        if (outtake2 != null) outtake2.setPower(power);
    }

    private void openStopper() {
        if (stopper != null) stopper.setPosition(STOPPER_OPEN);
        if (rgbLight != null) rgbLight.setPosition(RGB_GREEN);
        if (rgbLight2 != null) rgbLight2.setPosition(RGB_GREEN);
    }

    private void stopMechanisms() {
        if (outtake != null) outtake.setPower(0);
        if (outtake2 != null) outtake2.setPower(0);
        if (turret != null) turret.setPower(0.0);
        if (stopper != null) stopper.setPosition(STOPPER_CLOSED);
        if (rgbLight != null) rgbLight.setPosition(RGB_RED);
        if (rgbLight2 != null) rgbLight2.setPosition(RGB_RED);
    }

    private void setRamp(double travel) {
        double t = Math.max(0.0, Math.min(1.0, travel));
        if (armLeft != null) armLeft.setPosition(ARM_LEFT_DOWN + t * (ARM_LEFT_UP - ARM_LEFT_DOWN));
        if (armRight != null) armRight.setPosition(ARM_RIGHT_DOWN + t * (ARM_RIGHT_UP - ARM_RIGHT_DOWN));
    }
    // --------------------------------

    public Path sHOOT() {
        return Paths.line(shoot, sHOOT).reverseTangent();
    }

    public Path park() {
        return Paths.line(sHOOT, park).reverseTangent();
    }
}