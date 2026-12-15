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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 * HamzaSTv2a = HamzaST, same route and same shooting, but written as a simple top-to-bottom list.
 *   1. drives forward to the shooting spot (path1, then shoot)
 *   2. shoots 5 balls, one at a time (to change that: add or remove a shootOne() line in shootBalls())
 *   3. drives over to the flower area and parks (path3, then path4)
 * The flower bar stays up the whole time. The robot's position is saved for teleop (PoseHandoff).
 */
@Autonomous(name = "HamzaSTv2a", group = "Autonomous")
public class HamzaSTv2a extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Spots on the field: (x, y, direction the robot faces in degrees). The paths at the bottom connect them.
    private final Pose start = poseFactory.of(58.5076, 8.9767, 90);
    private final Pose path1 = poseFactory.of(58.5299, 21.0505, 90);
    private final Pose shootStart = poseFactory.of(58.5299, 21.0505, 90);
    private final Pose shoot = poseFactory.of(58.5437, 23.615, 90);
    private final Pose point3Start = poseFactory.of(58.5437, 23.615, 90);
    private final Pose point3 = poseFactory.of(13.0652, 82.0109, 0);
    private final Pose point3Control1 = poseFactory.of(18.8472, 38.6611, 0);
    private final Pose point4Start = poseFactory.of(13.0652, 82.0109, 0);
    private final Pose point4 = poseFactory.of(13.0681, 101.3189, 0);

    // ==========================================
    // SHOOTER SETTINGS - COPIED FROM TELEOP V3c
    // ==========================================

    // flywheel speed to shoot at
    private static final double TARGET_VELOCITY = 1450.0;

    // the flywheel is "ready" when its speed has stayed between TARGET - 30 and TARGET + 50 for STEADY_MS in a row
    private static final double READY_BELOW = 30;
    private static final double READY_ABOVE = 50;

    private static final double STEADY_MS = 150;

    // when the stopper opens, the transfer first runs backward for BACKOFF_MS so the ball isn't pressing on the stopper
    private static final double BACKOFF_MS = 150;
    private static final double BACKOFF_POWER = 0.3;

    // then the transfer pushes forward for FEED_MS. That sends one ball into the flywheel.
    private static final double FEED_MS = 70;
    private static final double TRANSFER_POWER = -0.8;

    // after each ball the stopper stays closed at least this long, so the flywheel can get back up to speed
    private static final double MIN_CLOSED_MS = 1000;

    // gentle forward push while the stopper is closed, so the next ball moves up to the stopper
    private static final double STAGE_POWER = -0.15;

    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS = 0.0;

    private static final double FLOWER_UP_POS = 1.0;

    // ==========================================
    // HARDWARE
    // ==========================================

    private DcMotorEx shooterLeft;
    private DcMotorEx shooterRight;

    private DcMotor transferLeft;
    private DcMotor transferRight;

    private Servo stopperServo;

    private Servo flowerServo1;
    private Servo flowerServo2;

    // two stopwatches:
    private final ElapsedTime closedTimer = new ElapsedTime();   // how long the stopper has been closed since the last ball
    private final ElapsedTime steadyTimer = new ElapsedTime();   // how long the flywheel has been at the right speed

    private double currentSpeed;

    // ==========================================
    // INITIALIZE SHOOTER
    // ==========================================

    // Runs once at INIT: finds the motors and servos, sets which way they spin, closes the stopper, lifts the flower bar.
    private void initializeShooter() {

        shooterLeft = hardwareMap.get(DcMotorEx.class, "sl");
        shooterRight = hardwareMap.get(DcMotorEx.class, "sr");

        transferLeft = hardwareMap.get(DcMotor.class, "tl");
        transferRight = hardwareMap.get(DcMotor.class, "tr");

        stopperServo = hardwareMap.get(Servo.class, "ss");

        shooterLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterRight.setDirection(DcMotorSimple.Direction.REVERSE);

        transferLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        transferRight.setDirection(DcMotorSimple.Direction.FORWARD);

        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transferLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        stopperServo.setDirection(Servo.Direction.FORWARD);

        stopperServo.setPosition(STOPPER_CLOSED_POS);

        // flower bar up, so it stays out of the way for the whole auton
        flowerServo1 = hardwareMap.get(Servo.class, "f1");
        flowerServo2 = hardwareMap.get(Servo.class, "f2");

        flowerServo1.setDirection(Servo.Direction.FORWARD);
        flowerServo2.setDirection(Servo.Direction.REVERSE);

        flowerServo1.setPosition(FLOWER_UP_POS);
        flowerServo2.setPosition(FLOWER_UP_POS);

        setTransfer(0);
    }

    // ==========================================
    // SHOOTER METHODS
    // ==========================================

    private void setShooterVelocity(double velocity) {
        shooterLeft.setVelocity(velocity);
        shooterRight.setVelocity(velocity);
    }

    private double shooterSpeed() {
        return (shooterLeft.getVelocity()
                + shooterRight.getVelocity()) / 2.0;
    }

    private void setTransfer(double power) {
        transferLeft.setPower(power);
        transferRight.setPower(power);
    }

    // true once the flywheel has stayed at the right speed for STEADY_MS.
    // Every time the speed is outside the range, the stopwatch starts over.
    private boolean shooterReady() {

        currentSpeed = shooterSpeed();

        if (currentSpeed < TARGET_VELOCITY - READY_BELOW
                || currentSpeed > TARGET_VELOCITY + READY_ABOVE) {

            steadyTimer.reset();
        }

        return steadyTimer.milliseconds() >= STEADY_MS;
    }

    // ==========================================
    // AUTONOMOUS SHOOTING COMMANDS
    // ==========================================
    // instant(...)   = do this one thing right now
    // waitMs(...)    = wait this many milliseconds
    // waitUntil(...) = wait until this becomes true
    // sequential(...) = do the steps one after another, top to bottom

    // Shoots ONE ball.
    private Command shootOne() {

        return sequential(

                // open the stopper and back the ball off it
                instant(() -> stopperServo.setPosition(STOPPER_OPEN_POS)),
                instant(() -> setTransfer(BACKOFF_POWER)),
                waitMs(BACKOFF_MS),

                // push one ball into the flywheel
                instant(() -> setTransfer(TRANSFER_POWER)),
                waitMs(FEED_MS),

                // close the stopper and gently move the next ball up to it
                instant(() -> stopperServo.setPosition(STOPPER_CLOSED_POS)),
                instant(() -> setTransfer(STAGE_POWER)),

                // stay closed until the flywheel is ready again AND at least MIN_CLOSED_MS has passed
                instant(() -> steadyTimer.reset()),
                instant(() -> closedTimer.reset()),
                waitUntil(() -> shooterReady() && closedTimer.milliseconds() >= MIN_CLOSED_MS)
        );
    }

    // Shoots all the balls. To shoot more or fewer, add or remove a shootOne() line.
    private Command shootBalls() {

        return sequential(

                // stopper closed, flywheel spinning up, next ball moving up to the stopper
                instant(() -> stopperServo.setPosition(STOPPER_CLOSED_POS)),
                instant(() -> setShooterVelocity(TARGET_VELOCITY)),
                instant(() -> setTransfer(STAGE_POWER)),

                // wait for the flywheel to get up to speed
                instant(() -> steadyTimer.reset()),
                waitUntil(() -> shooterReady()),

                shootOne(),
                shootOne(),
                shootOne(),
                shootOne(),
                shootOne(),

                // everything off
                instant(() -> setTransfer(0)),
                instant(() -> setShooterVelocity(0))
        );
    }

    // ==========================================
    // AUTONOMOUS ROUTINE
    // ==========================================

    // The whole auton: these jobs run one after another, top to bottom.
    public Command autoRoutine() {

        return sequential(

                follow(follower, path1()),

                follow(follower, shoot()),

                // shoot the balls before continuing
                shootBalls(),

                follow(follower, path3()),

                follow(follower, path4())

        );
    }

    // ==========================================
    // RUN AUTONOMOUS
    // ==========================================

    @Override
    public void runOpMode() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        initializeShooter();

        follower.setPose(path1);

        follower.update();

        telemetry.addLine("HamzaSTv2a Ready");
        telemetry.addLine("Shooter Initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // hand the whole auton to the scheduler...
        schedule(autoRoutine());

        // ...then loop until the auton ends. Each time around:
        while (opModeIsActive()) {

            // work out where the robot is and steer the drive motors along the current path
            follower.update();

            // run whichever step is active right now
            Scheduler.execute();

            // save the pose every loop so teleop can pick it up (even if auton is stopped early)
            PoseHandoff.save(follower.pose());

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            telemetry.addData("Shooter Speed", shooterSpeed());
            telemetry.addData("Target Speed", TARGET_VELOCITY);

            if (follower.currentPath() != null) {

                telemetry.addData(
                        "Current path distance remaining",
                        follower.distanceToEndpoint()
                );

                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        setTransfer(0);

        stopperServo.setPosition(STOPPER_CLOSED_POS);

        setShooterVelocity(0);
    }


    // The paths. Each one goes from one spot to another (line = straight, curve = bends toward the control point).
    public Path path1() {

        return Paths.line(start, path1)
                .linear(start, path1);
    }

    public Path shoot() {

        return Paths.line(shootStart, shoot)
                .linear(shootStart, shoot);
    }

    public Path path3() {

        return Paths.curve(point3Start, point3Control1, point3)
                .linear(point3Start, point3);
    }

    public Path path4() {

        return Paths.line(point4Start, point4)
                .linear(point4Start, point4);
    }
}
