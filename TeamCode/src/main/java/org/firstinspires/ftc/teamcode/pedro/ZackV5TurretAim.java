package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.math.Pose;

/*
 * ZackV5TurretAim - points the V5 turret at the HIVE. Not a TeleOp - a helper.
 * Same idea as V2's AimController (camera says WHERE the HIVE is, a fast sensor holds the aim
 * between camera frames), but it turns the TURRET instead of the robot, and it remembers the
 * HIVE as a POINT instead of a heading.
 *
 * HOW IT WORKS
 *   1. Camera sees our HIVE -> using the Pinpoint pose from the moment the picture was TAKEN, it saves
 *      where the HIVE is (a point, in inches, in the Pinpoint's frame).
 *   2. Every loop -> from the Pinpoint pose NOW it works out the turret angle that points at that
 *      point. This keeps working when the camera can't see the HIVE (the chassis Limelight only sees
 *      about 27 deg either side of straight ahead), e.g. while the chassis turns.
 *   3. HIVE more than TURRET_LIMIT_DEG (90) to either side -> the turret goes back to CENTER. It locks
 *      on again only once the HIVE is back inside REENTER_DEG (85), so it can't flicker at the edge.
 *   4. Never seen the HIVE yet -> the turret stays at CENTER.
 *
 * GEOMETRY (CAD "BIOBUZZ V5 - pollen robot R69", the real robot matches it). Robot frame: x forward,
 * y LEFT, inches, from the robot center (CAD 0,0). Measure the Pinpoint pod offsets from this SAME
 * center when you run the Pinpoint Tuner.
 *   turret spin center : x -2.68, y 0.00
 *   Limelight lens     : x +4.23, y +0.32  (height and tilt are in ZackV5HiveTarget)
 *
 * ANGLES: + = LEFT, the same way as Pedro's heading and ZackV5Robot.turretDeg().
 */
public class ZackV5TurretAim {

    // ---- geometry (CAD R69) ----
    static final double TURRET_X_IN = -2.68, TURRET_Y_IN = 0.00;
    static final double CAMERA_X_IN = 4.23,  CAMERA_Y_IN = 0.32;

    // ---- range ----
    static final double LIMIT_DEG   = ZackV5Robot.TURRET_LIMIT_DEG;   // 90
    static final double REENTER_DEG = 85.0;

    // ---- camera reading -> remembered point ----
    static final double SMOOTHING = 0.35;             // how much of each new reading to take (0..1)
    static final double NEW_SPOT_JUMP_IN = 18.0;      // a reading this far from the saved point replaces it outright
    static final double NO_3D_DISTANCE_IN = 60.0;     // distance to assume if the camera gives an angle only

    // ---- control (TO TUNE on the robot with ZackV5TurretAimTest) ----
    public double kP = 0.015;       // power per degree off
    public double kD = 0.0008;      // power per deg/s of (target speed - turret speed): damping
    public double kV = 0.0;         // power per deg/s of target speed: lets it keep up while the chassis turns
    public double kS = 0.04;        // small push to beat friction, only when not on target
    public double maxPower = 0.50;
    static final double TOLERANCE_DEG = 1.5;
    static final double RATE_SMOOTHING = 0.3;

    // ---- pose history (to match each camera picture with where the robot WAS) ----
    private static final int HISTORY = 128;
    private final double[] hT = new double[HISTORY], hX = new double[HISTORY], hY = new double[HISTORY], hH = new double[HISTORY];
    private int hIndex = 0, hCount = 0;

    // ---- state ----
    private boolean hasHive = false;
    private double hiveX, hiveY;
    private double lastSeenSec = -1;
    private boolean outOfRange = false;
    private double wantDeg = 0;        // angle that would point at the HIVE (can be past 90)
    private double targetDeg = 0;      // what the turret is told (0 when out of range / no HIVE)
    private double targetRate = 0;     // deg/s
    private double lastTarget = 0, lastTime = -1;
    private double errorDeg = 0, power = 0;
    private boolean mode = false;      // last loop's "aiming at the HIVE" (true) or "at center" (false)

    /** Forget the saved HIVE spot (turret goes to CENTER until the camera sees it again). */
    public void forget() {
        hasHive = false;
        outOfRange = false;
    }

    /**
     * Call once per loop.
     * @param pose           Pinpoint pose now (inches, radians, + = left)
     * @param turretDeg      turret angle now (ZackV5Robot.turretDeg())
     * @param turretRateDegS turret speed now, deg/s, + = left
     * @param hive           ZackV5HiveTarget, already update()d this loop
     * @param batteryScale   12 V / battery volts
     * @return turret power, + = LEFT. Send it through ZackV5Robot.setTurretPower() (it enforces +/-90).
     */
    public double update(Pose pose, double turretDeg, double turretRateDegS, ZackV5HiveTarget hive, double batteryScale) {
        double now = System.nanoTime() / 1e9;
        remember(now, pose);

        // 1. camera -> saved HIVE point
        if (hive.seenThisFrame()) {
            double then = now - hive.frameAgeMs() / 1000.0;
            int i = historyIndexAt(then);
            double px = hX[i], py = hY[i], ph = hH[i];
            double f, l;
            if (hive.has3D()) {
                f = hive.fwdIn();
                l = hive.leftIn();
            } else {
                double b = Math.toRadians(-hive.aimErrorDeg());
                f = NO_3D_DISTANCE_IN * Math.cos(b);
                l = NO_3D_DISTANCE_IN * Math.sin(b);
            }
            double rf = CAMERA_X_IN + f, rl = CAMERA_Y_IN + l;          // from the robot center
            double x = px + rf * Math.cos(ph) - rl * Math.sin(ph);
            double y = py + rf * Math.sin(ph) + rl * Math.cos(ph);
            if (!hasHive || Math.hypot(x - hiveX, y - hiveY) > NEW_SPOT_JUMP_IN) {
                hiveX = x;
                hiveY = y;
            } else {
                hiveX += SMOOTHING * (x - hiveX);
                hiveY += SMOOTHING * (y - hiveY);
            }
            hasHive = true;
            lastSeenSec = now;
        }

        // 2. saved point -> turret angle from the turret's own spin center
        if (hasHive) {
            double h = pose.heading();
            double tx = pose.x() + TURRET_X_IN * Math.cos(h) - TURRET_Y_IN * Math.sin(h);
            double ty = pose.y() + TURRET_X_IN * Math.sin(h) + TURRET_Y_IN * Math.cos(h);
            double dx = hiveX - tx, dy = hiveY - ty;
            double f = dx * Math.cos(h) + dy * Math.sin(h);
            double l = -dx * Math.sin(h) + dy * Math.cos(h);
            wantDeg = Math.toDegrees(Math.atan2(l, f));
            // 3. range rule: past 90 -> CENTER; back in only inside 85
            if (!outOfRange && Math.abs(wantDeg) > LIMIT_DEG) outOfRange = true;
            if (outOfRange && Math.abs(wantDeg) < REENTER_DEG) outOfRange = false;
        }
        boolean aiming = hasHive && !outOfRange;
        targetDeg = aiming ? wantDeg : 0.0;

        // target speed (for keeping up while the chassis turns); reset when switching HIVE <-> CENTER
        if (lastTime > 0 && aiming == mode) {
            double dt = now - lastTime;
            if (dt > 0.002 && dt < 0.2) {
                targetRate += RATE_SMOOTHING * ((targetDeg - lastTarget) / dt - targetRate);
            }
        } else {
            targetRate = 0;
        }
        mode = aiming;
        lastTarget = targetDeg;
        lastTime = now;

        // 4. turret power
        errorDeg = targetDeg - turretDeg;
        double p = kP * errorDeg + kD * (targetRate - turretRateDegS) + kV * targetRate;
        if (Math.abs(errorDeg) > TOLERANCE_DEG) p += Math.copySign(kS, errorDeg);
        p *= batteryScale;
        power = Math.max(-maxPower, Math.min(maxPower, p));
        return power;
    }

    // ---- read-outs ----
    public boolean hasHive() { return hasHive; }
    public boolean outOfRange() { return outOfRange; }
    public boolean aiming() { return hasHive && !outOfRange; }
    public boolean onTarget() { return aiming() && Math.abs(errorDeg) <= TOLERANCE_DEG; }
    public double wantDeg() { return wantDeg; }
    public double targetDeg() { return targetDeg; }
    public double targetRate() { return targetRate; }
    public double errorDeg() { return errorDeg; }
    public double power() { return power; }
    public double hiveX() { return hiveX; }
    public double hiveY() { return hiveY; }
    /** Seconds since the camera last saw the HIVE (-1 = never). */
    public double secondsSinceSeen() { return lastSeenSec < 0 ? -1 : System.nanoTime() / 1e9 - lastSeenSec; }

    public String state() {
        if (!hasHive) return "NO HIVE YET - at CENTER";
        if (outOfRange) return String.format("HIVE %+.0f deg = past %.0f - at CENTER (back in under %.0f)", wantDeg, LIMIT_DEG, REENTER_DEG);
        return onTarget() ? "LOCKED" : "TURNING TO HIVE";
    }

    private void remember(double t, Pose p) {
        hT[hIndex] = t;
        hX[hIndex] = p.x();
        hY[hIndex] = p.y();
        hH[hIndex] = p.heading();
        hIndex = (hIndex + 1) % HISTORY;
        if (hCount < HISTORY) hCount++;
    }

    private int historyIndexAt(double t) {
        int best = (hIndex - 1 + HISTORY) % HISTORY;
        double bestDiff = Double.MAX_VALUE;
        for (int k = 0; k < hCount; k++) {
            double d = Math.abs(hT[k] - t);
            if (d < bestDiff) { bestDiff = d; best = k; }
        }
        return best;
    }
}