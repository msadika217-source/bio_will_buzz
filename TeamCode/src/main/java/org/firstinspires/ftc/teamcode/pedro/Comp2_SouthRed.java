package org.firstinspires.ftc.teamcode;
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

@Autonomous(name = "Comp2_SouthRed", group = "Autonomous")
public class Comp2_SouthRed extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose garden = poseFactory.of(8.4694, 8.2878, 270);
    private final Pose gardenControl1 = poseFactory.of(8.2284, 65.5568, 0);
    private final Pose shootGardenStart = poseFactory.of(8.4694, 8.2878, 0);
    private final Pose shootGarden = poseFactory.of(59.7406, 126.1463, 270);
    private final Pose shootGardenControl1 = poseFactory.of(22.1697, 17.9459, 0);
    private final Pose shootGardenControl2 = poseFactory.of(22.862, 131.2395, 0);
    private final Pose intakeFlowerStart = poseFactory.of(59.7406, 126.1463, 0);
    private final Pose intakeFlower = poseFactory.of(45.6969, 131.8495, 100);
    private final Pose shootFlowerStart = poseFactory.of(45.6969, 131.8495, -108);
    private final Pose shootFlower = poseFactory.of(50.169, 110.0881, 270);
    private final Pose strafeAccuracy = poseFactory.of(22.0944, 109.2044, 1.8029);
    private final Pose intakeOtherFlowerStart = poseFactory.of(22.0944, 109.2044, 0);
    private final Pose intakeOtherFlower = poseFactory.of(11.3003, 44.5695, 180);
    private final Pose intakeOtherFlowerControl1 = poseFactory.of(31.9888, 71.263, 0);
    private final Pose shootTwoFlower = poseFactory.of(49.7, 119.8679, -117.0201);
    private final Pose parkStart = poseFactory.of(49.7, 119.8679, 0);
    private final Pose park = poseFactory.of(5.0703, 97.1324, 0);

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
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path garden() {
        return Paths.curve(start, gardenControl1, garden).linear(start, garden);
    }

    public Path shootGarden() {
        return Paths.curve(shootGardenStart, shootGardenControl1, shootGardenControl2, shootGarden).linear(shootGardenStart, shootGarden);
    }

    public Path intakeFlower() {
        return Paths.line(intakeFlowerStart, intakeFlower).linear(intakeFlowerStart, intakeFlower);
    }

    public Path shootFlower() {
        return Paths.line(shootFlowerStart, shootFlower).linear(shootFlowerStart, shootFlower);
    }

    public Path strafeAccuracy() {
        return Paths.line(shootFlower, strafeAccuracy).reverseTangent();
    }

    public Path intakeOtherFlower() {
        return Paths.curve(intakeOtherFlowerStart, intakeOtherFlowerControl1, intakeOtherFlower).linear(intakeOtherFlowerStart, intakeOtherFlower);
    }

    public Path shootTwoFlower() {
        return Paths.line(intakeOtherFlower, shootTwoFlower).reverseTangent();
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }
}
