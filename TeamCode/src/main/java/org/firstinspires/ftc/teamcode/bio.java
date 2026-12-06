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
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "bio", group = "Autonomous")
public class bio extends LinearOpMode {

    private static final double TRANSFER_POWER = -1.0;   // pulls pollen in (same as HamzaTeli's L2)
    private static final double INTAKE_MS = 1500;        // TUNE: how long intakeFor() runs at a flower
    private static final double SHOOT_MS  = 1500;        // TUNE: how long shootFor() feeds the shooter

    private static final double TARGET_SHOOTER_VELOCITY = 1600; // encoder ticks per second
    private static final double VELOCITY_TOLERANCE = 100;         // same as HamzaTeli2
    private static final double STEADY_MS = 150;                  // same as HamzaTeli2
    private static final double SPINUP_TIMEOUT_MS = 2000;         // shoot anyway if never steady
    // Pedro says a path is done when it's CLOSE, but the robot can still be turning a few degrees.
    // Wait this long at each shooting spot before shooting. TUNE: 0 = old behavior.
    private static final double SETTLE_MS = 300;

    private static final double FLOWER_UP_POS   = 1.0;
    private static final double FLOWER_DOWN_POS = 0.6;   // TUNE with ServoTuner (HamzaTeli2 uses 0.6)
    private static final double FLOWER_MOVE_MS  = 750;   // time for the bar to get there
    private static final double BACKUP_INCHES   = 6;     // TUNE: how far to back out of a flower after intaking
    // FLOWER 1 HEIGHT: change this to move where the robot stops at flower 1 up/down on the field (y).
    // Bigger = higher (+y). Robot stopped too low, so it was raised by 2 in. It moves all 6 flower-1 points below together.
    private static final double FLOWER1_Y_SHIFT = 2;
    // If the robot hasn't finished driving into / out of a flower by then (it's pushing against the flower),
    // stop trying and go to the next step. TUNE: too short = it gives up before reaching the flower.
    private static final double FLOWER_DRIVE_TIMEOUT_MS = 1500;

    // Same as HamzaTeli2 (swapped: 0.5 blocks, 0.0 lets pollen through). TUNE with ServoTuner.
    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS   = 0.0;

    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo flowerServo1, flowerServo2;
    private Servo stopperServo;
    private final ElapsedTime steadyTimer = new ElapsedTime();

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose shoot = poseFactory.of(55.9836, 19.9337, 90);
    private final Pose flowerDownStart = poseFactory.of(55.9836, 19.9337, 90);
    private final Pose flowerDown = poseFactory.of(22.4056, 46.5406, 180);
    private final Pose intakeStart = poseFactory.of(22.4056, 46.5406, 180);
    private final Pose intake = poseFactory.of(10.4038, 46.5385, 180);
    private final Pose flowerUpStart = poseFactory.of(10.4038, 46.5385, 180);
    private final Pose flowerUp = poseFactory.of(21.1528, 46.5323, 180);
    private final Pose point5Start = poseFactory.of(21.1528, 46.5323, 180);
    private final Pose point5 = poseFactory.of(31.3701, 63.1214, 0);
    private final Pose point6Start = poseFactory.of(31.3701, 63.1214, 0);
    private final Pose point6 = poseFactory.of(32.3788, 119.0007, 0);
    private final Pose shoot_2Start = poseFactory.of(32.3788, 119.0007, 0);
    private final Pose shoot_2 = poseFactory.of(58.2375, 124.2996, 270);
    private final Pose flowerDown_2Start = poseFactory.of(58.2375, 124.2996, 270);
    private final Pose flowerDown_2 = poseFactory.of(46.4146, 118.2959, 90);
    private final Pose intake_2Start = poseFactory.of(46.4146, 118.2959, 90);
    private final Pose intake_2 = poseFactory.of(46.5532, 129.5662, 90);
    private final Pose flowerUp_2Start = poseFactory.of(46.5532, 129.5662, 90);
    private final Pose flowerUp_2 = poseFactory.of(46.3888, 118.4415, 90);
    private final Pose shoot_3Start = poseFactory.of(46.3888, 118.4415, 90);
    private final Pose shoot_3 = poseFactory.of(57.6468, 123.9153, 270);
    private final Pose point12Start = poseFactory.of(57.6468, 123.9153, 180);
    private final Pose point12 = poseFactory.of(30.2411, 122.5486, 180);
    private final Pose point13Start = poseFactory.of(30.2411, 122.5486, 180);
    private final Pose point13 = poseFactory.of(30.463, 130.6375, 180);
    private final Pose point14Start = poseFactory.of(30.463, 130.6375, 180);
    private final Pose point14 = poseFactory.of(11.2687, 130.5025, 180);
    private final Pose point15Start = poseFactory.of(11.2687, 130.5025, 180);
    private final Pose point15 = poseFactory.of(11.3915, 114.8346, 180);

    Command followFor(Path path, double ms) {
        return race(follow(follower, path), waitMs(ms));
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, shoot()),
                waitMs(SETTLE_MS),   // let the robot stop turning before shooting
                shootFor(SHOOT_MS),

                follow(follower, flowerDown()),
                lowerFlower(),

                follow(follower, intake()),
                intakeFor(INTAKE_MS),

                follow(follower, flowerUp()),
                liftFlower(),

                follow(follower, path5()),
                follow(follower, path6()),

                follow(follower, shoot_2()),
                waitMs(SETTLE_MS),   // let the robot stop turning before shooting
                shootFor(SHOOT_MS),

                follow(follower, flowerDown_2()),
                lowerFlower(),

                follow(follower, intake_2()),
                intakeFor(INTAKE_MS),

                follow(follower, flowerUp_2()),
                liftFlower(),

                follow(follower, shoot_3()),
                waitMs(SETTLE_MS),   // let the robot stop turning before shooting
                shootFor(SHOOT_MS),

                follow(follower, path12()),
                follow(follower, path13()),
                follow(follower, path14()),
                follow(follower, path15())
        );
    }

    Command lowerFlower() {
        return sequential(
                instant(() -> setFlower(FLOWER_DOWN_POS)),
                waitMs(FLOWER_MOVE_MS)
        );
    }

    Command liftFlower() {
        return sequential(
                instant(() -> setFlower(FLOWER_UP_POS)),
                waitMs(FLOWER_MOVE_MS)
        );
    }

    Command intakeFor(double ms) {
        return sequential(
                instant(() -> setTransfer(TRANSFER_POWER)),
                waitMs(ms),
                instant(() -> setTransfer(0))
        );
    }

    Command shootFor(double ms) {
        return sequential(
                instant(() -> setShooterVelocity(TARGET_SHOOTER_VELOCITY)),
                instant(() -> steadyTimer.reset()),
                race(waitUntil(() -> shooterReady()), waitMs(SPINUP_TIMEOUT_MS)),
                instant(() -> stopperServo.setPosition(STOPPER_OPEN_POS)),
                intakeFor(ms),
                instant(() -> stopperServo.setPosition(STOPPER_CLOSED_POS)),
                instant(() -> setShooterPower(0))
        );
    }
    private void setFlower(double position) {
        flowerServo1.setPosition(position);
        flowerServo2.setPosition(position);
    }
    private void setTransfer(double power) {
        transferLeft.setPower(power);
        transferRight.setPower(power);
    }

    private void setShooterPower(double power) {
        shooterLeft.setPower(power);
        shooterRight.setPower(power);
    }

    private void setShooterVelocity(double ticksPerSecond) {
        shooterLeft.setVelocity(ticksPerSecond);
        shooterRight.setVelocity(ticksPerSecond);
    }

    private double shooterSpeed() {
        return (shooterLeft.getVelocity() + shooterRight.getVelocity()) / 2.0;
    }

    // True only once the speed has stayed close to the target for STEADY_MS.
    private boolean shooterReady() {
        double error = Math.abs(shooterSpeed() - TARGET_SHOOTER_VELOCITY);
        if (error > VELOCITY_TOLERANCE) {
            steadyTimer.reset();
        }
        return steadyTimer.milliseconds() >= STEADY_MS;
    }


    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);   // sets up the 4 drive motors and the Pinpoint
        follower.setPose(shoot);
        follower.update();

        transferLeft  = hardwareMap.get(DcMotor.class, "tl");
        transferRight = hardwareMap.get(DcMotor.class, "tr");
        shooterLeft  = hardwareMap.get(DcMotorEx.class, "sl");
        shooterRight = hardwareMap.get(DcMotorEx.class, "sr");
        flowerServo1 = hardwareMap.get(Servo.class, "f1");
        flowerServo2 = hardwareMap.get(Servo.class, "f2");
        stopperServo = hardwareMap.get(Servo.class, "ss");

        shooterLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterRight.setDirection(DcMotorSimple.Direction.REVERSE);

        transferLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        transferRight.setDirection(DcMotorSimple.Direction.FORWARD);

        flowerServo1.setDirection(Servo.Direction.FORWARD);
        flowerServo2.setDirection(Servo.Direction.REVERSE);
        stopperServo.setDirection(Servo.Direction.FORWARD);

        // FLOAT: the flywheel coasts down instead of braking hard. RUN_USING_ENCODER: needed for setVelocity.
        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        stopperServo.setPosition(STOPPER_CLOSED_POS);
        flowerServo1.setPosition(FLOWER_UP_POS);
        flowerServo2.setPosition(FLOWER_UP_POS);

        telemetry.addLine("Ready. Press START.");
        telemetry.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("shooter speed", shooterSpeed());

            // save the pose every loop so teleop can pick it up (even if auton is stopped early)
            PoseHandoff.x = follower.pose().x();
            PoseHandoff.y = follower.pose().y();
            PoseHandoff.headingRad = follower.pose().heading();

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        setTransfer(0);
        setShooterPower(0);
    }

    public Path shoot() {
        return Paths.line(start, shoot).linear(start, shoot);
    }

    public Path flowerDown() {
        return Paths.line(flowerDownStart, flowerDown).linear(flowerDownStart, flowerDown);
    }

    public Path intake() {
        return Paths.line(intakeStart, intake).linear(intakeStart, intake);
    }

    public Path flowerUp() {
        return Paths.line(flowerUpStart, flowerUp).linear(flowerUpStart, flowerUp);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path shoot_2() {
        return Paths.line(shoot_2Start, shoot_2).linear(shoot_2Start, shoot_2);
    }

    public Path flowerDown_2() {
        return Paths.line(flowerDown_2Start, flowerDown_2).linear(flowerDown_2Start, flowerDown_2);
    }

    public Path intake_2() {
        return Paths.line(intake_2Start, intake_2).linear(intake_2Start, intake_2);
    }

    public Path flowerUp_2() {
        return Paths.line(flowerUp_2Start, flowerUp_2).linear(flowerUp_2Start, flowerUp_2);
    }

    public Path shoot_3() {
        return Paths.line(shoot_3Start, shoot_3).linear(shoot_3Start, shoot_3);
    }

    public Path path12() {
        return Paths.line(point12Start, point12).linear(point12Start, point12);
    }

    public Path path13() {
        return Paths.line(point13Start, point13).linear(point13Start, point13);
    }

    public Path path14() {
        return Paths.line(point14Start, point14).linear(point14Start, point14);
    }

    public Path path15() {
        return Paths.line(point15Start, point15).linear(point15Start, point15);
    }
}

