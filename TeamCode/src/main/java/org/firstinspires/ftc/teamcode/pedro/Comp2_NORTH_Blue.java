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

@Autonomous(name = "Comp2_NORTH_Blue", group = "Autonomous")
public class Comp2_NORTH_Blue extends LinearOpMode {

    private Follower follower;

    // Hardware components
    private DcMotorEx intake, intake2, outtake, outtake2, turret;
    private ServoImplEx armLeft, armRight, stopper;
    private Servo rgbLight, rgbLight2;
    private HiveTarget hive;
    private AimController aim;

    // Constants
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

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose shoot = poseFactory.of(62.2142, 140.5145, 270);
    private final Pose shoot_2 = poseFactory.of(61.2065, 132.5727, 180);
    private final Pose intakeFlower = poseFactory.of(47.8685, 132.4583, 91.9243);
    private final Pose intakeFlowerControl1 = poseFactory.of(49.0259, 98.0089, 0);
    private final Pose sHOOTStart = poseFactory.of(47.8685, 132.4583, 0);
    private final Pose sHOOT = poseFactory.of(43.4318, 116.5485, 270);
    private final Pose iNTAKEFlower = poseFactory.of(11.3675, 45.2532, -6.8737);
    private final Pose iNTAKEFlowerControl1 = poseFactory.of(18.6848, 85.0743, 0);
    private final Pose iNTAKEFlowerControl2 = poseFactory.of(41.531, 41.6171, 0);
    private final Pose shootFlowerStart = poseFactory.of(11.3675, 45.2532, 0);
    private final Pose shootFlower = poseFactory.of(61.3078, 9.7165, -180);
    private final Pose park = poseFactory.of(7.7554, 94.7328, -97.3011);
    private final Pose parkControl1 = poseFactory.of(5.2525, 75.1972, 0);

    // Autonomous routine using instant command wrappers for actions
    public Command autoRoutine() {
        return sequential(
                follow(follower, shoot()),
                instant(() -> shootOuttake(1.0)),
                waitMs(500),
                instant(() -> openStopper()),
                waitMs(500),
                instant(() -> stopMechanisms()),
                follow(follower, intakeFlower()),
                instant(() -> runIntake(1.0)),
                waitMs(500),
                follow(follower, sHOOT()),
                instant(() -> stopIntake()),
                instant(() -> shootOuttake(1.0)),
                waitMs(500),
                instant(() -> openStopper()),
                waitMs(500),
                instant(() -> stopMechanisms()),
                follow(follower, iNTAKEFlower()),
                instant(() -> runIntake(1.0)),
                waitMs(500),
                follow(follower, shootFlower()),
                instant(() -> stopIntake()),
                instant(() -> shootOuttake(1.0)),
                waitMs(500),
                instant(() -> openStopper()),
                waitMs(500),
                instant(() -> stopMechanisms()),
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

    // --- Mechanism Helper Methods ---
    private void runIntake(double power) {
        intake.setPower(power);
        intake2.setPower(power);
    }

    private void stopIntake() {
        intake.setPower(0);
        intake2.setPower(0);
    }

    private void shootOuttake(double power) {
        outtake.setPower(power);
        if (outtake2 != null) outtake2.setPower(power);
    }

    private void openStopper() {
        stopper.setPosition(STOPPER_OPEN);
        if (rgbLight != null) rgbLight.setPosition(RGB_GREEN);
        if (rgbLight2 != null) rgbLight2.setPosition(RGB_GREEN);
    }

    private void stopMechanisms() {
        outtake.setPower(0);
        if (outtake2 != null) outtake2.setPower(0);
        stopper.setPosition(STOPPER_CLOSED);
        if (rgbLight != null) rgbLight.setPosition(RGB_RED);
        if (rgbLight2 != null) rgbLight2.setPosition(RGB_RED);
    }

    private void setRamp(double travel) {
        travel = Math.max(0.0, Math.min(1.0, travel));
        if (armLeft != null) armLeft.setPosition(ARM_LEFT_DOWN + travel * (ARM_LEFT_UP - ARM_LEFT_DOWN));
        if (armRight != null) armRight.setPosition(ARM_RIGHT_DOWN + travel * (ARM_RIGHT_UP - ARM_RIGHT_DOWN));
    }
    // --------------------------------

    public Path shoot() {
        return Paths.line(shoot, shoot_2).linear(shoot, shoot_2);
    }

    public Path intakeFlower() {
        return Paths.curve(shoot_2, intakeFlowerControl1, intakeFlower).tangent();
    }

    public Path sHOOT() {
        return Paths.line(sHOOTStart, sHOOT).linear(sHOOTStart, sHOOT);
    }

    public Path iNTAKEFlower() {
        return Paths.curve(sHOOT, iNTAKEFlowerControl1, iNTAKEFlowerControl2, iNTAKEFlower).reverseTangent();
    }

    public Path shootFlower() {
        return Paths.line(shootFlowerStart, shootFlower).linear(shootFlowerStart, shootFlower);
    }

    public Path park() {
        return Paths.curve(shootFlower, parkControl1, park).reverseTangent();
    }
}