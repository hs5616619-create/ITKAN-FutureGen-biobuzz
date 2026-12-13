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

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.6835, 8.8445, 180);
    private final Pose shoot1 = poseFactory.of(58.5459, 8.8551, 180);
    private final Pose point2Start = poseFactory.of(58.5459, 8.8551, 180);
    private final Pose point2 = poseFactory.of(9.7, 8.2857, 180);
    private final Pose shoot2Start = poseFactory.of(9.7, 8.2857, 180);
    private final Pose shoot2 = poseFactory.of(33.3329, 8.4887, 180);
    private final Pose flowerDownDuringStart = poseFactory.of(33.3329, 8.4887, 180);
    private final Pose flowerDownDuring = poseFactory.of(21.8504, 46.8723, 180);
    private final Pose point5Start = poseFactory.of(21.8504, 46.8723, 180);
    private final Pose point5 = poseFactory.of(12.8165, 46.6229, 180);
    private final Pose point6 = poseFactory.of(21.4105, 47.0601, -177.0874);
    private final Pose point7Start = poseFactory.of(21.4105, 47.0601, 90);
    private final Pose point7 = poseFactory.of(33.2008, 118.185, 90);
    private final Pose point7Control1 = poseFactory.of(37.6789, 52.1702, 0);
    private final Pose shoot2ThenFlowerDownStart = poseFactory.of(33.2008, 118.185, 90);
    private final Pose shoot2ThenFlowerDown = poseFactory.of(46.6892, 117.9291, 90);
    private final Pose wait2000ThenShoot3 = poseFactory.of(46.6246, 129.3391, 90);
    private final Pose point10Start = poseFactory.of(46.6246, 129.3391, 90);
    private final Pose point10 = poseFactory.of(41.0619, 117.9211, 90);
    private final Pose flowerUpDuringStart = poseFactory.of(41.0619, 117.9211, 90);
    private final Pose flowerUpDuring = poseFactory.of(12.3724, 61.5882, 90);
    private final Pose flowerUpDuringControl1 = poseFactory.of(16.3613, 54.3821, 0);
    private final Pose point12 = poseFactory.of(12.5667, 94.5354, 90);
    private final Pose point13 = poseFactory.of(12.6245, 94.3333, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                waitMs(2000),
                follow(follower, shoot1()),
                waitMs(1500),
                follow(follower, path2()),
                waitMs(1500),
                follow(follower, shoot2()),
                waitMs(2000),
                follow(follower, flowerDownDuring()),
                follow(follower, path5()),
                waitMs(1500),
                follow(follower, path6()),
                follow(follower, path7()),
                follow(follower, shoot2ThenFlowerDown()),
                waitMs(2000),
                follow(follower, wait2000ThenShoot3()),
                waitMs(4000),
                follow(follower, path10()),
                follow(follower, flowerUpDuring()),
                follow(follower, path12()),
                follow(follower, path13())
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

    public Path shoot1() {
        return Paths.line(start, shoot1).linear(start, shoot1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path shoot2() {
        return Paths.line(shoot2Start, shoot2).linear(shoot2Start, shoot2);
    }

    public Path flowerDownDuring() {
        return Paths.line(flowerDownDuringStart, flowerDownDuring).linear(flowerDownDuringStart, flowerDownDuring);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).reverseTangent();
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7).linear(point7Start, point7);
    }

    public Path shoot2ThenFlowerDown() {
        return Paths.line(shoot2ThenFlowerDownStart, shoot2ThenFlowerDown).linear(shoot2ThenFlowerDownStart, shoot2ThenFlowerDown);
    }

    public Path wait2000ThenShoot3() {
        return Paths.line(shoot2ThenFlowerDown, wait2000ThenShoot3).constant(wait2000ThenShoot3);
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10);
    }

    public Path flowerUpDuring() {
        return Paths.curve(flowerUpDuringStart, flowerUpDuringControl1, flowerUpDuring).linear(flowerUpDuringStart, flowerUpDuring);
    }

    public Path path12() {
        return Paths.line(flowerUpDuring, point12).constant(point12);
    }

    public Path path13() {
        return Paths.line(point12, point13).constant(point13);
    }
}
