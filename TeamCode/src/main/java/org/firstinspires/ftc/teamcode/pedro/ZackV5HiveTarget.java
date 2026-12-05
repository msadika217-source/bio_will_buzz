package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.List;

/*
 * ZackV5HiveTarget - V2's HiveTarget, copied and adapted for V5's CHASSIS-mounted Limelight.
 * Not a TeleOp - a helper for ZackV5TurretAim.
 *
 * Same HIVE rules as V2 (Competition Manual sections 9.6, 9.9, 10.5.1, G417):
 *   - Each alliance has ONE HIVE with TWO CELLS. Only the upward-facing CELL scores.
 *   - Each CELL has a 4-tag cluster (36h11, 3.25 in) on its BOTTOM, facing down:
 *       RED HIVE : 30-33 (far side), 34-37 (audience side)
 *       BLUE HIVE: 38-41 (audience side), 42-45 (far side)
 *     Tag centers sit at -6.50, -2.75, +2.75, +6.50 in from the cluster center.
 *   - The upward CELL's tags are roughly 15 in HIGHER than the downward CELL's.
 *
 * WHICH CELL: the UPWARD cell when it can tell (both clusters seen -> the higher one; one seen -> it
 * counts as UP if above UP_CELL_MIN_HEIGHT_IN). If it can't tell, it still uses our HIVE's visible
 * cluster (like V2's final TeleOp aim: any tag of our own HIVE), and upKnown() says so.
 *
 * WHAT'S NEW FOR V5: besides the left/right angle, it gives the cluster center as a point
 * relative to the CAMERA, flat on the floor plane: fwdIn() (forward) and leftIn() (left), in inches.
 * ZackV5TurretAim turns that into a point it remembers, so the turret keeps aiming when the
 * camera can't see the HIVE (the Limelight only sees about 27 deg either side of straight ahead).
 *
 * CAMERA (CAD "BIOBUZZ V5 - pollen robot R69", checked Dec 5 - the real robot matches the CAD):
 *   lens 9.06 in above the floor, tilted UP 42.0 deg, pointing straight ahead (no left/right turn).
 */
public class ZackV5HiveTarget {

    public enum Alliance { ANY, RED, BLUE }

    // ---- V5 camera (CAD R69) ----
    static final double CAMERA_HEIGHT_IN = 9.06;
    static final double CAMERA_PITCH_DEG = 42.0;
    // ---- same as V2 ----
    static final double UP_CELL_MIN_HEIGHT_IN = 41.0;   // a lone cluster above this = upward CELL
    static final int APRILTAG_PIPELINE = 0;              // pipeline slot set to AprilTag in the Limelight web page
    static final double METERS_TO_INCHES = 39.3701;
    static final double[] TAG_OFFSETS_IN = {-6.50, -2.75, 2.75, 6.50};
    static final long MAX_STALENESS_MS = 150;            // ignore frames older than this

    static final int[] RED_HIVE  = {30, 34};
    static final int[] BLUE_HIVE = {38, 42};

    private final Limelight3A limelight;
    private Alliance alliance = Alliance.ANY;

    private boolean seenThisFrame = false;
    private double aimErrorDeg = 0;     // + = RIGHT of the camera's center line (like V2)
    private double distanceIn = -1;     // straight-line, camera to cluster center; -1 = no 3D
    private double fwdIn = 0, leftIn = 0, heightIn = Double.NaN;
    private boolean has3D = false;
    private boolean upKnown = false;
    private int clusterBase = -1;
    private int tagsSeen = 0;
    private double frameAgeMs = 0;
    private String debug = "not started";
    private String cells = "-";

    private static class Cluster {
        int base, tags;
        double aimDeg;
        double distIn = -1;
        double fwd, left, heightIn = Double.NaN;
        boolean has3D;
        boolean up;
    }

    public ZackV5HiveTarget(HardwareMap hardwareMap, String name) {
        limelight = hardwareMap.get(Limelight3A.class, name);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();
    }

    public void setAlliance(Alliance a) { alliance = a; }
    public Alliance getAlliance() { return alliance; }
    public void stop() { limelight.stop(); }

    public void update() {
        seenThisFrame = false;
        LLResult result = limelight.getLatestResult();
        if (result == null) { debug = "no data from Limelight (not connected?)"; return; }
        if (result.getPipelineIndex() != APRILTAG_PIPELINE) {
            debug = "Limelight on pipeline " + result.getPipelineIndex() + ", need " + APRILTAG_PIPELINE;
            return;
        }
        if (result.getStaleness() > MAX_STALENESS_MS) {
            debug = "old data (" + result.getStaleness() + " ms) - camera frozen?";
            return;
        }
        if (!result.isValid()) { debug = "connected, no tag in view"; cells = "-"; return; }

        double age = result.getCaptureLatency() + result.getTargetingLatency() + result.getStaleness();

        List<LLResultTypes.FiducialResult> all = result.getFiducialResults();
        StringBuilder ids = new StringBuilder();
        for (LLResultTypes.FiducialResult t : all) ids.append(t.getFiducialId()).append(' ');
        debug = "tags in view: " + (ids.length() == 0 ? "none" : ids.toString().trim());

        StringBuilder cellText = new StringBuilder();
        Cluster best = null;
        if (alliance != Alliance.BLUE) best = better(best, pick(RED_HIVE, all, cellText));
        if (alliance != Alliance.RED)  best = better(best, pick(BLUE_HIVE, all, cellText));
        cells = cellText.length() == 0 ? "none of ours" : cellText.toString().trim();

        if (best != null) {
            aimErrorDeg = best.aimDeg;
            distanceIn = best.distIn;
            fwdIn = best.fwd;
            leftIn = best.left;
            heightIn = best.heightIn;
            has3D = best.has3D;
            upKnown = best.up;
            clusterBase = best.base;
            tagsSeen = best.tags;
            frameAgeMs = age;
            seenThisFrame = true;
        }
    }

    /** Of one HIVE: the UP cell if it can tell, otherwise the visible cluster (nearest). Null if none visible. */
    private Cluster pick(int[] hive, List<LLResultTypes.FiducialResult> all, StringBuilder text) {
        Cluster a = cluster(hive[0], all);
        Cluster b = cluster(hive[1], all);
        Cluster chosen;
        if (a != null && b != null && !Double.isNaN(a.heightIn) && !Double.isNaN(b.heightIn)) {
            chosen = a.heightIn >= b.heightIn ? a : b;          // both seen: the higher one is UP
            chosen.up = true;
        } else {
            Cluster only = (a != null && b != null) ? better(a, b) : (a != null ? a : b);
            if (only == null) return null;
            only.up = !Double.isNaN(only.heightIn) && only.heightIn >= UP_CELL_MIN_HEIGHT_IN;
            chosen = only;
        }
        for (Cluster c : new Cluster[]{a, b}) {
            if (c == null) continue;
            text.append(shortName(c.base))
                    .append(Double.isNaN(c.heightIn) ? " h=?" : String.format(" h=%.0fin", c.heightIn))
                    .append(c == chosen ? (c.up ? " UP<-aim  " : " ?<-aim  ") : "  ");
        }
        return chosen;
    }

    /** Prefer a known UP cell, then the nearer one. */
    private static Cluster better(Cluster x, Cluster y) {
        if (x == null) return y;
        if (y == null) return x;
        if (x.up != y.up) return x.up ? x : y;
        double dx = x.distIn > 0 ? x.distIn : 1e6;
        double dy = y.distIn > 0 ? y.distIn : 1e6;
        return dy < dx ? y : x;
    }

    private Cluster cluster(int base, List<LLResultTypes.FiducialResult> all) {
        List<LLResultTypes.FiducialResult> tags = new ArrayList<>();
        for (LLResultTypes.FiducialResult t : all) {
            int id = t.getFiducialId();
            if (id >= base && id < base + 4) tags.add(t);
        }
        if (tags.isEmpty()) return null;

        Cluster c = new Cluster();
        c.base = base;
        c.tags = tags.size();

        // Camera space: x = right, y = down, z = out of the lens (inches).
        List<double[]> pts = new ArrayList<>();
        List<Double> offs = new ArrayList<>();
        double txSum = 0;
        for (LLResultTypes.FiducialResult t : tags) {
            txSum += t.getTargetXDegrees();
            Pose3D pose = t.getTargetPoseCameraSpace();
            if (pose == null) continue;
            Position p = pose.getPosition();
            if (p.x == 0 && p.y == 0 && p.z == 0) continue;   // all-zero = no 3D for this tag
            pts.add(new double[]{p.x * METERS_TO_INCHES, p.y * METERS_TO_INCHES, p.z * METERS_TO_INCHES});
            offs.add(TAG_OFFSETS_IN[t.getFiducialId() - base]);
        }
        double txAvg = txSum / tags.size();
        if (pts.isEmpty()) {                 // no 3D: angle only
            c.aimDeg = txAvg;
            c.has3D = false;
            return c;
        }

        // Cluster CENTER (not just one tag), so the aim doesn't shift when only some tags show.
        double[] center;
        if (pts.size() >= 2) {
            int ia = 0, ib = 0;
            for (int i = 0; i < offs.size(); i++) {
                if (offs.get(i) < offs.get(ia)) ia = i;
                if (offs.get(i) > offs.get(ib)) ib = i;
            }
            double span = offs.get(ib) - offs.get(ia);
            double[] pa = pts.get(ia), pb = pts.get(ib);
            double[] u = {(pb[0] - pa[0]) / span, (pb[1] - pa[1]) / span, (pb[2] - pa[2]) / span};
            double oa = offs.get(ia);
            center = new double[]{pa[0] - oa * u[0], pa[1] - oa * u[1], pa[2] - oa * u[2]};
        } else {
            center = pts.get(0);
        }
        c.distIn = Math.sqrt(center[0] * center[0] + center[1] * center[1] + center[2] * center[2]);

        // Undo the camera's upward tilt -> robot directions (forward, left, up) from the lens.
        double pitch = Math.toRadians(CAMERA_PITCH_DEG);
        double cx = center[0], cy = center[1], cz = center[2];
        c.fwd  = cy * Math.sin(pitch) + cz * Math.cos(pitch);
        c.left = -cx;
        double up = -cy * Math.cos(pitch) + cz * Math.sin(pitch);
        c.heightIn = CAMERA_HEIGHT_IN + up;
        c.aimDeg = -Math.toDegrees(Math.atan2(c.left, c.fwd));   // + = RIGHT, flat on the floor
        c.has3D = true;
        return c;
    }

    // ---- results ----
    public boolean seenThisFrame() { return seenThisFrame; }
    /** Degrees RIGHT (+) / LEFT (-) of straight ahead, flat on the floor. */
    public double aimErrorDeg() { return aimErrorDeg; }
    public boolean has3D() { return has3D; }
    /** Cluster center relative to the LENS, flat on the floor: inches forward / left. Only if has3D(). */
    public double fwdIn() { return fwdIn; }
    public double leftIn() { return leftIn; }
    public double heightIn() { return heightIn; }
    public double distanceIn() { return distanceIn; }
    public boolean upKnown() { return upKnown; }
    public double frameAgeMs() { return frameAgeMs; }
    public String debug() { return debug; }
    public String cells() { return cells; }
    public int tagsSeen() { return seenThisFrame ? tagsSeen : 0; }

    public String status() {
        LLStatus s = limelight.getStatus();
        if (s == null) return "no status";
        return String.format("pipeline %d (%s), %d fps, %.0fC",
                s.getPipelineIndex(), s.getPipelineType(), (int) s.getFps(), s.getTemp());
    }

    public String clusterName() {
        switch (clusterBase) {
            case 30: return "RED far CELL (30-33)";
            case 34: return "RED audience CELL (34-37)";
            case 38: return "BLUE audience CELL (38-41)";
            case 42: return "BLUE far CELL (42-45)";
            default: return "none";
        }
    }

    private static String shortName(int base) {
        switch (base) {
            case 30: return "RED far";
            case 34: return "RED aud";
            case 38: return "BLUE aud";
            case 42: return "BLUE far";
            default: return "?";
        }
    }
}