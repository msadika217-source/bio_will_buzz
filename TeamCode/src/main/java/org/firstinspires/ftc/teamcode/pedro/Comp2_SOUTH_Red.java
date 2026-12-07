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

import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * Comp2_SouthRed - same route as Comp2_SouthRed.pp.json in the Pedro Pathing Visualizer, fixed so the
 * REAL V5 robot (17.9 in long x 16.6 in wide, from the CAD) can drive it:
 *
 *   1. NO SPINNING ON THE SPOT: every path now STARTS at the heading the previous path ENDED at.
 *      (The visualizer's "...Start" headings were 0, so the robot had to whip up to 152 deg between paths.)
 *   2. WALLS: start, garden corner and park moved so the robot fits inside the field
 *      (park was 3.6 in INSIDE the left wall).
 *   3. TURNS NEAR WALLS finish early (garden: by 60% of the path, intakeFlower: by 70%) so the
 *      robot isn't diagonal while it's close to a wall.
 *   4. shootTwoFlower curves a little left (control point 18, 105): the straight line passed about
 *      2 in from the centre structure; now about 10 in.
 *
 * !! Constants.java must be fixed before this can follow ANY path: its Foresight numbers say the robot
 * !! tops out at 3.8 in/s, and two drive motors are mapped to each other's names. Fix that, re-tune, then run this.
 */
@Autonomous(name = "Comp2_SOUTH_Red", group = "Autonomous")
public class Comp2_SOUTH_Red extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---- where the robot goes (x, y in inches, heading in degrees) ----
    private final Pose start          = poseFactory.of(56, 8.64, 90);           // was y 8: back flush on the wall
    private final Pose gardenControl1 = poseFactory.of(8.2284, 65.5568, 0);     // control points: heading not used
    private final Pose garden         = poseFactory.of(9.5, 10.3, 270);         // was (8.47, 8.29): robot was in the walls
    private final Pose shootGardenControl1 = poseFactory.of(22.1697, 17.9459, 0);
    private final Pose shootGardenControl2 = poseFactory.of(22.862, 131.2395, 0);
    private final Pose shootGarden    = poseFactory.of(59.7406, 126.1463, 270);
    private final Pose intakeFlower   = poseFactory.of(45.6969, 131.8495, 100);
    private final Pose shootFlower    = poseFactory.of(50.169, 110.0881, 270);
    private final Pose strafeAccuracy = poseFactory.of(22.0944, 109.2044, 1.8029);
    private final Pose intakeOtherFlowerControl1 = poseFactory.of(31.9888, 71.263, 0);
    private final Pose intakeOtherFlower = poseFactory.of(11.3003, 44.5695, 180);
    private final Pose shootTwoFlowerControl1 = poseFactory.of(18, 105, 0);     // NEW: keeps it off the centre structure
    private final Pose shootTwoFlower = poseFactory.of(49.7, 119.8679, -117.0201);
    private final Pose park           = poseFactory.of(9.6, 97.1324, 0);        // was x 5.07: back was 3.6 in inside the wall

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, garden()),
                follow(follower, shootGarden()),
                follow(follower, intakeFlower()),
                follow(follower, shootFlower()),
                follow(follower, strafeAccuracy()),
                follow(follower, intakeOtherFlower()),
                follow(follower, shootTwoFlower()),
                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading (deg)", Math.toDegrees(follower.pose().heading()));

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    // Each path starts where (and facing where) the last one ended.

    /** 90 -> 270 (turns clockwise, like the visualizer), turn done by 60% so it drives into the corner straight. */
    public Path garden() {
        return Paths.curve(start, gardenControl1, garden).linear(start, garden, 0.6);
    }

    /** Keeps facing 270 the whole way (was: snap to 0, then turn back to 270). */
    public Path shootGarden() {
        return Paths.curve(garden, shootGardenControl1, shootGardenControl2, shootGarden).linear(garden, shootGarden);
    }

    /** 270 -> 100, turn done by 70% so it isn't diagonal next to the far wall. */
    public Path intakeFlower() {
        return Paths.line(shootGarden, intakeFlower).linear(shootGarden, intakeFlower, 0.7);
    }

    /** 100 -> 270 (was: snap to -108 first). */
    public Path shootFlower() {
        return Paths.line(intakeFlower, shootFlower).linear(intakeFlower, shootFlower);
    }

    /** 270 -> 1.8 while it drives (was: snap to 1.8 first). */
    public Path strafeAccuracy() {
        return Paths.line(shootFlower, strafeAccuracy).linear(shootFlower, strafeAccuracy);
    }

    /** 1.8 -> 180 (was: start at 0). */
    public Path intakeOtherFlower() {
        return Paths.curve(strafeAccuracy, intakeOtherFlowerControl1, intakeOtherFlower).linear(strafeAccuracy, intakeOtherFlower);
    }

    /** 180 -> -117 while it drives (was: snap to -117 first), curved away from the centre structure. */
    public Path shootTwoFlower() {
        return Paths.curve(intakeOtherFlower, shootTwoFlowerControl1, shootTwoFlower).linear(intakeOtherFlower, shootTwoFlower);
    }

    /** -117 -> 0 while it drives (was: snap to 0 first). */
    public Path park() {
        return Paths.line(shootTwoFlower, park).linear(shootTwoFlower, park);
    }
}