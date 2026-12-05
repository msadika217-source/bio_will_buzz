package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/*
 * ZackV5TurretAimTest - first test of the turret locking onto the HIVE (Limelight + Pinpoint).
 * Uses ZackV5Robot, ZackV5HiveTarget and ZackV5TurretAim (all in the pedro folder).
 *
 * Locks onto the RED HIVE only (tags 30-37) for now: change HIVE_TO_AIM_AT below for BLUE.
 *
 * In the real TeleOp the aim will be ON from START with no button (as asked). In THIS test it starts
 * OFF and Cross turns it on, so the first time the turret moves by itself you are ready for it.
 *
 * !! BEFORE INIT: turret at CENTER (line up your marks) and the robot sitting STILL (the Pinpoint's
 * !! gyro calibrates at INIT). The turret encoder and the Pinpoint both zero at INIT.
 *
 * CONTROLS (gamepad 1, this test only)
 *   Cross           : aim ON / OFF
 *   Circle          : STOP - aim OFF, turret power 0
 *   Left stick      : drive (40%)      Right stick L/R: turn (40%)
 *   D-pad UP / DOWN : kP +/- 0.002
 *   D-pad RIGHT/LEFT: kD +/- 0.0002
 *   R1 / L1         : kV +/- 0.0005
 *   Options         : forget the saved HIVE spot
 *
 * THE STEPS
 *   1. RED HIVE in front of the robot, 3-6 ft away. INIT, then START.
 *      "Limelight" must list tags 30-37 and "cells" must show a RED cell.
 *   2. Cross. The turret must turn to the HIVE and say LOCKED.
 *      Turns the WRONG way or keeps going -> Circle at once and send me the screen.
 *   3. Turn the robot SLOWLY with the right stick: the turret must stay on the HIVE, also once the
 *      camera can't see it any more. Past 90 deg it must go back to CENTER, and lock again when you
 *      turn back (inside 85 deg).
 *   4. Wobbles around the HIVE -> kP down (D-pad DOWN) or kD up (D-pad RIGHT).
 *      Lags behind while the robot turns -> kV up (R1).
 *   5. Send me the screen with the kP / kD / kV you liked.
 *   Driving AROUND (not just turning) only stays accurate after the Pinpoint Tuner. Turning in place
 *   works now: the Pinpoint's gyro does the heading.
 */
@TeleOp(name = "ZackV5TurretAimTest", group = "V5 Test")
public class ZackV5TurretAimTest extends OpMode {

    static final double DRIVE_MAX = 0.40;
    static final ZackV5HiveTarget.Alliance HIVE_TO_AIM_AT = ZackV5HiveTarget.Alliance.RED;   // RED for now

    private ZackV5Robot robot;
    private ZackV5HiveTarget hive;
    private final ZackV5TurretAim aim = new ZackV5TurretAim();
    private boolean aimOn = false;
    private double volts = 0;
    private boolean pCross, pCirc, pUp, pDown, pLeft, pRight, pR1, pL1, pOpt;

    @Override
    public void init() {
        robot = new ZackV5Robot(hardwareMap);
        hive = new ZackV5HiveTarget(hardwareMap, ZackV5Robot.LIMELIGHT);
        hive.setAlliance(HIVE_TO_AIM_AT);
        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Turret at CENTER? Robot still? Then START, and Cross to turn the aim on.");
        telemetry.addData("HIVE", hive.getAlliance() + " (tags 30-37)");
        if (!robot.missing().isEmpty()) telemetry.addData("!! MISSING", String.join(", ", robot.missing()));
        telemetry.update();
    }

    @Override
    public void loop() {
        robot.update();
        hive.update();

        // battery (lowest hub reading, smoothed)
        double raw = 0;
        for (VoltageSensor v : hardwareMap.getAll(VoltageSensor.class)) {
            double x = v.getVoltage();
            if (x > 5.0 && (raw == 0 || x < raw)) raw = x;
        }
        if (raw > 0) volts = volts == 0 ? raw : volts + 0.2 * (raw - volts);
        double scale = volts > 9.0 ? 12.0 / volts : 1.0;

        // ---- buttons ----
        if (gamepad1.cross && !pCross) aimOn = !aimOn;
        if (gamepad1.circle && !pCirc) aimOn = false;
        if (gamepad1.dpad_up && !pUp)       aim.kP += 0.002;
        if (gamepad1.dpad_down && !pDown)   aim.kP = Math.max(0, aim.kP - 0.002);
        if (gamepad1.dpad_right && !pRight) aim.kD += 0.0002;
        if (gamepad1.dpad_left && !pLeft)   aim.kD = Math.max(0, aim.kD - 0.0002);
        if (gamepad1.right_bumper && !pR1)  aim.kV += 0.0005;
        if (gamepad1.left_bumper && !pL1)   aim.kV = Math.max(0, aim.kV - 0.0005);
        if (gamepad1.options && !pOpt)      aim.forget();
        pCross = gamepad1.cross; pCirc = gamepad1.circle; pUp = gamepad1.dpad_up; pDown = gamepad1.dpad_down;
        pLeft = gamepad1.dpad_left; pRight = gamepad1.dpad_right; pR1 = gamepad1.right_bumper; pL1 = gamepad1.left_bumper;
        pOpt = gamepad1.options;

        // ---- drive (robot-centric, 40%) ----
        double fwd = -gamepad1.left_stick_y * DRIVE_MAX;
        double strafe = gamepad1.left_stick_x * DRIVE_MAX;
        double turn = gamepad1.right_stick_x * DRIVE_MAX;
        double fl = fwd + strafe + turn, fr = fwd - strafe - turn, bl = fwd - strafe + turn, br = fwd + strafe - turn;
        double m = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br))));
        if (robot.frontLeft != null)  robot.frontLeft.setPower(fl / m);
        if (robot.frontRight != null) robot.frontRight.setPower(fr / m);
        if (robot.backLeft != null)   robot.backLeft.setPower(bl / m);
        if (robot.backRight != null)  robot.backRight.setPower(br / m);

        // ---- turret ----
        Pose pose = robot.pose();
        double turretDeg = robot.turretDeg();
        double turretRate = robot.turret == null ? 0 : robot.turret.getVelocity() / ZackV5Robot.TURRET_TICKS_PER_DEG;
        double power = aim.update(pose, turretDeg, turretRate, hive, scale);
        robot.setTurretPower(aimOn ? power : 0);

        // ---- screen ----
        telemetry.addLine("Cross = aim ON/OFF | Circle = STOP | D-pad U/D kP | D-pad R/L kD | R1/L1 kV | Options = forget HIVE");
        telemetry.addData("AIM", aimOn ? aim.state() : "OFF (Cross to turn on)");
        telemetry.addData("turret", "%+.1f deg -> target %+.1f (error %+.1f) | power %.2f | %+.0f deg/s",
                turretDeg, aim.targetDeg(), aim.errorDeg(), aimOn ? power : 0, turretRate);
        telemetry.addData("HIVE direction", aim.hasHive() ? String.format("%+.1f deg from the turret (+ = left)", aim.wantDeg()) : "not seen yet");
        telemetry.addData("saved HIVE spot", aim.hasHive()
                ? String.format("x %.1f  y %.1f in | last seen %.1f s ago", aim.hiveX(), aim.hiveY(), aim.secondsSinceSeen()) : "-");
        telemetry.addLine("");
        telemetry.addData("Limelight", "%s | %s", hive.debug(), hive.status());
        telemetry.addData("cells (" + hive.getAlliance() + ")", hive.cells());
        if (hive.seenThisFrame()) {
            telemetry.addData("camera sees", "%s | %d tags | %+.1f deg | %s", hive.clusterName(), hive.tagsSeen(), hive.aimErrorDeg(),
                    hive.has3D() ? String.format("%.0f in fwd, %+.0f in left, %.0f in high", hive.fwdIn(), hive.leftIn(), hive.heightIn())
                            : "no 3D (angle only)");
        }
        telemetry.addData("Pinpoint", "x %.1f  y %.1f in | heading %.1f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("gains", "kP %.3f | kD %.4f | kV %.4f | kS %.2f | max %.2f", aim.kP, aim.kD, aim.kV, aim.kS, aim.maxPower);
        telemetry.addData("battery", "%.2f V", volts);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (robot != null) {
            robot.setTurretPower(0);
            robot.stopAll();
        }
        if (hive != null) hive.stop();
    }
}