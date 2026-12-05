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

@Autonomous(name = "Comp2_NORTH_Red", group = "Autonomous")
public class Comp2_NORTH_Red extends LinearOpMode {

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

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose shootPose = poseFactory.of(62.2142, 140.5145, 270);
    private final Pose shoot_2 = poseFactory.of(61.2065, 132.5727, 180);
    private final Pose intakeFlowerPose = poseFactory.of(47.8685, 132.4583, 91.9243);
    private final Pose intakeFlowerControl1 = poseFactory.of(49.0259, 98.0089, 0);
    private final Pose sHOOTStart = poseFactory.of(47.8685, 132.4583, 0);
    private final Pose sHOOTPose = poseFactory.of(43.4318, 116.5485, 270);
    private final Pose iNTAKEFlowerPose = poseFactory.of(11.3675, 45.2532, -6.8737);
    private final Pose iNTAKEFlowerControl1 = poseFactory.of(18.6848, 85.0743, 0);
    private final Pose iNTAKEFlowerControl2 = poseFactory.of(41.531, 41.6171, 0);
    private final Pose shootFlowerStart = poseFactory.of(11.3675, 45.2532, 0);
    private final Pose shootFlowerPose = poseFactory.of(61.3078, 9.7165, -180);
    private final Pose parkPose = poseFactory.of(7.7554, 94.7328, -97.3011);
    private final Pose parkControl1 = poseFactory.of(5.2525, 75.1972, 0);

    // Autonomous routine incorporating turret aiming and mechanism execution
    public Command autoRoutine() {
        return sequential(
                follow(follower, shootPath()),
                instant(this::aimTurretToTarget),
                waitMs(800),
                instant(() -> shootOuttake(1.0)),
                waitMs(500),
                instant(this::openStopper),
                waitMs(500),
                instant(this::stopMechanisms),
                follow(follower, intakeFlowerPath()),
                instant(() -> runIntake(1.0)),
                waitMs(500),
                follow(follower, sHOOTPath()),
                instant(this::stopIntake),
                instant(this::aimTurretToTarget),
                waitMs(800),
                instant(() -> shootOuttake(1.0)),
                waitMs(500),
                instant(this::openStopper),
                waitMs(500),
                instant(this::stopMechanisms),
                follow(follower, iNTAKEFlowerPath()),
                instant(() -> runIntake(1.0)),
                waitMs(500),
                follow(follower, shootFlowerPath()),
                instant(this::stopIntake),
                instant(this::aimTurretToTarget),
                waitMs(800),
                instant(() -> shootOuttake(1.0)),
                waitMs(500),
                instant(this::openStopper),
                waitMs(500),
                instant(this::stopMechanisms),
                follow(follower, parkPath())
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

        follower.setPose(shootPose);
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

    public Path shootPath() {
        return Paths.line(shootPose, shoot_2).linear(shootPose, shoot_2);
    }

    public Path intakeFlowerPath() {
        return Paths.curve(shoot_2, intakeFlowerControl1, intakeFlowerPose).tangent();
    }

    public Path sHOOTPath() {
        return Paths.line(sHOOTStart, sHOOTPose).linear(sHOOTStart, sHOOTPose);
    }

    public Path iNTAKEFlowerPath() {
        return Paths.curve(sHOOTPose, iNTAKEFlowerControl1, iNTAKEFlowerControl2, iNTAKEFlowerPose).reverseTangent();
    }

    public Path shootFlowerPath() {
        return Paths.line(shootFlowerStart, shootFlowerPose).linear(shootFlowerStart, shootFlowerPose);
    }

    public Path parkPath() {
        return Paths.curve(shootFlowerPose, parkControl1, parkPose).reverseTangent();
    }
}