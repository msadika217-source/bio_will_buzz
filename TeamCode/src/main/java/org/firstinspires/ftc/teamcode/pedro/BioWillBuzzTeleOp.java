package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.drivetrain.DrivePowers;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;

@TeleOp(name = "BioBuzz TeleOp", group = "Drive")
public class BioWillBuzzTeleOp extends OpMode {

    // ======================= SETTINGS =======================
    static final String LIMELIGHT_NAME  = "limelight";
    static final double AIM_OFFSET_DEG  = 0.0;     // + if shots land LEFT, - if they land RIGHT
    // ========================================================

    private Mecanum drivetrain;
    private DcMotorEx intake;
    private DcMotorEx intake2;
    private DcMotorEx outtake;
    private DcMotor turret;
    private ServoImplEx AxonRight;

    private Stopper stopper;   // stopper servo + red/green light
    private HiveTarget hive;
    private AimController aim;
    private Battery battery;

    private boolean wasStopperOpen = false;

    @Override
    public void init() {
        // Read all hub sensors in one go each loop = faster loop = smoother aim.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake2 = hardwareMap.get(DcMotorEx.class, "intake2");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        turret = hardwareMap.get(DcMotor.class, "turret");

        stopper = new Stopper(hardwareMap);   // light shows RED while waiting
        battery = new Battery(hardwareMap);

        telemetry.setMsTransmissionInterval(50);
        hive = new HiveTarget(hardwareMap, LIMELIGHT_NAME);
        aim = new AimController(hardwareMap);
    }

    @Override
    public void init_loop() {
        hive.update();
        aim.update();
        battery.update();

        telemetry.addData("Limelight sees", hive.seenThisFrame()
                ? hive.clusterName() + (hive.distanceIn() > 0 ? String.format(" at %.0f in", hive.distanceIn()) : " (no distance)")
                : "nothing");
        telemetry.addData("Battery", "%.2f V", battery.volts());
        telemetry.update();
    }

    @Override
    public void start() {
        aim.resetHeading();
        stopper.startClosed();        // start CLOSED (red)
    }

    @Override
    public void loop() {
        aim.update();
        battery.update();
        hive.update();

        double forward = -gamepad1.left_stick_y; // Forward/backward
        double strafe  = -gamepad1.left_stick_x;  // Strafe left/right
        double turn    = -gamepad1.right_stick_x;  // Turn left/right

        // ---- Auto-aim (hold Cross) ----
        if (gamepad1.cross) {
            if (hive.seenThisFrame()) {
                aim.cameraUpdate(hive.aimErrorDeg() + AIM_OFFSET_DEG, hive.frameAgeMs());
            }
            if (aim.hasAim()) {
                turn = aim.turnPower(battery);   // Overrides right stick turn with auto-aim power
            }
        } else {
            aim.clearTarget();
        }

        drivetrain.drive(
                new DrivePowers(forward, strafe, turn),
                true // manual drive mode
        );

        // ---- Intake & Outtake controls ----
        if (gamepad1.square) {
            outtake.setPower(-1.0);
        } else if (gamepad1.circle) {
            outtake.setPower(1.0);
        } else {
            outtake.setPower(0.0);
        }

        if (gamepad1.square) {
            intake.setPower(-1.0);
            intake2.setPower(-1.0);
        } else if (gamepad1.circle) {
            intake.setPower(1.0);
            intake2.setPower(1.0);
        } else {
            intake.setPower(0.0);
            intake2.setPower(0.0);
        }


        // ---- Stopper toggle (D-pad UP) ----
        stopper.update(gamepad1.dpad_up);
        wasStopperOpen = stopper.isOpen();

        // ---- Telemetry Display ----
        telemetry.addData("Target", hive.hasTarget()
                ? String.format("%s | %d tags | %.0f in", hive.clusterName(), hive.tagsSeen(), hive.distanceIn())
                : "NO UPWARD CELL in view");
        telemetry.addData("Aim", gamepad1.cross
                ? (aim.hasAim() ? String.format("%s  %.1f deg off", aim.isLocked() ? "LOCKED" : "turning...", aim.error()) : "no tag in view")
                : "hold Cross to aim");
        telemetry.addData("Battery", "%.2f V %s", battery.volts(), battery.volts() < 12.0 ? " <- LOW, CHARGE" : "");
        telemetry.update();
    }
}