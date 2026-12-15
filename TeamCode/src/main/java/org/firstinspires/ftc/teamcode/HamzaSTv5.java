package org.firstinspires.ftc.teamcode;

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

/*
 * HamzaSTv5 = HamzaSTv4, but the robot TURNS IN PLACE before it drives, never while it drives.
 *
 * The new AutoPath route (second volley at the second hive), with the HamzaSTv2c shooting:
 *   1. shoots 4 balls from the start spot
 *   2. drives out, turns in place to face the pollen, drives in and picks up balls (transfer running)
 *   3. backs out, turns in place to face the second hive, drives up the field to it
 *   4. shoots 4 balls at the second hive, and stays there
 *
 * The robot never turns while it drives. It stops, turns in place, then drives.
 *
 * The shooting is test D ("clear pulses") from AutonShootTest2:
 *   - BANG-BANG flywheel: every loop, full power if slower than the target, no power if faster.
 *   - Nothing touches the stopper while it moves. For each ball:
 *       open the stopper and wait for it to get out of the way,
 *       push one ball,
 *       pull the next ball back off the stopper,
 *       close the stopper.
 * To shoot more or fewer balls: add or remove a shootOne() line in shootBalls().
 * The flower bar stays up the whole time. The robot's position is saved for teleop (PoseHandoff).
 */
@Autonomous(name = "HamzaSTv5", group = "Autonomous")
public class HamzaSTv5 extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Spots on the field: (x, y, direction the robot faces in degrees). The paths at the bottom connect them.
    private final Pose start = poseFactory.of(58.1726, 10.0109, 90);
    private final Pose shoot1 = poseFactory.of(58.2911, 9.9503, 90);
    private final Pose point2 = poseFactory.of(47.1359, 14.656, 90);
    // same spot as point2, but facing the pollen (180). The robot turns to this before it drives on.
    private final Pose point2Turned = poseFactory.of(47.1359, 14.656, 180);
    private final Pose point3 = poseFactory.of(19.115, 8.5346, 180);
    private final Pose point4 = poseFactory.of(8.8218, 8.3126, 180);
    private final Pose point5 = poseFactory.of(33.5857, 17.1786, 180);
    // same spot as point5, but facing the second hive (270). The robot turns to this before it drives on.
    private final Pose point5Turned = poseFactory.of(33.5857, 17.1786, 270);
    private final Pose point6 = poseFactory.of(34.3781, 104.5998, 270);
    private final Pose shoot2 = poseFactory.of(58.2555, 125.9181, 270);

    // ==========================================
    // ROUTE SETTINGS
    // ==========================================

    // the robot can still be turning a little when a path ends. Wait this long at the shooting spot before shooting.
    private static final double SETTLE_MS = 300;

    // the turn is done when the robot is within this many degrees of where it should face
    private static final double TURN_CLOSE_DEGREES = 5;

    // if the turn never gets that close, drive anyway after this long, so the auton never gets stuck
    private static final double TURN_TIMEOUT_MS = 1500;

    // transfer power while picking up balls
    private static final double INTAKE_POWER = -1.0;

    // how long to sit at the pollen (point4). 0 = no wait.
    private static final double INTAKE_PAUSE_MS = 1500;

    // ==========================================
    // SHOOTER SETTINGS
    // ==========================================

    // flywheel speed for each volley (encoder ticks per second). The two spots are different distances
    // from their hives, so each one has its own number. TUNE both.
    private static final double SHOOT1_VELOCITY = 1450.0;   // first volley, from the start spot
    private static final double SHOOT2_VELOCITY = 1450.0;   // second volley, at the second hive

    // the flywheel is "ready" when its speed has stayed between target - 20 and target + 50 for STEADY_MS in a row
    private static final double READY_BELOW = 20;
    private static final double READY_ABOVE = 50;
    private static final double STEADY_MS = 100;

    // if the flywheel never gets ready, shoot anyway after this long, so the auton never gets stuck
    private static final double READY_TIMEOUT_MS = 3000;

    // after the stopper opens, wait this long before pushing, so the stopper is fully out of the way
    private static final double OPEN_WAIT_MS = 150;

    // then the transfer pushes for FEED_MS. That sends one ball into the flywheel.
    // A ball goes short? Raise it (try 140). Two balls on one opening? Lower it.
    private static final double FEED_MS = 100;
    private static final double FEED_POWER = -0.8;

    // then the transfer runs backward for PULLBACK_MS, so the next ball is not under the stopper when it closes
    private static final double PULLBACK_MS = 80;
    private static final double PULLBACK_POWER = 0.3;

    // after each ball the stopper stays closed at least this long, so the flywheel can get back up to speed
    private static final double MIN_CLOSED_MS = 500;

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

    // the speed bang-bang is holding the flywheel at. 0 = flywheel off.
    private double flywheelTarget = 0;

    private CsvLog log;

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

        // RUN_WITHOUT_ENCODER: the hub does NOT control the speed, our bang-bang code does. getVelocity() still works.
        shooterLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // BRAKE so the transfer stops dead when a push ends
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

    // sets the speed bang-bang holds. 0 turns the flywheel off right away.
    private void setShooterVelocity(double velocity) {
        flywheelTarget = velocity;
        if (velocity <= 0) {
            shooterLeft.setPower(0);
            shooterRight.setPower(0);
        }
    }

    // BANG-BANG: call this every loop. Slower than the target = full power, at or above it = no power (coasts).
    // Each motor is checked on its own.
    private void bangBang() {
        if (flywheelTarget <= 0) return;

        if (shooterLeft.getVelocity() < flywheelTarget) shooterLeft.setPower(1.0);
        else shooterLeft.setPower(0);

        if (shooterRight.getVelocity() < flywheelTarget) shooterRight.setPower(1.0);
        else shooterRight.setPower(0);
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

        double speed = shooterSpeed();

        if (speed < flywheelTarget - READY_BELOW
                || speed > flywheelTarget + READY_ABOVE) {

            steadyTimer.reset();
        }

        return steadyTimer.milliseconds() >= STEADY_MS;
    }

    // true when the robot is facing the same way as this spot (within TURN_CLOSE_DEGREES).
    // cos() is used so 179 degrees and -179 degrees count as close together.
    private boolean facing(Pose spot) {
        double off = follower.pose().heading() - spot.heading();
        return Math.cos(off) >= Math.cos(Math.toRadians(TURN_CLOSE_DEGREES));
    }

    // Turns in place: the robot stays on this spot and turns to face the way the spot says.
    // Done when it is facing that way, or after TURN_TIMEOUT_MS.
    private Command turnTo(Pose spot) {

        return sequential(
                instant(() -> follower.hold(spot)),
                race(
                        waitUntil(() -> facing(spot)),
                        waitMs(TURN_TIMEOUT_MS)
                )
        );
    }

    // ==========================================
    // AUTONOMOUS SHOOTING COMMANDS
    // ==========================================
    // instant(...)    = do this one thing right now
    // waitMs(...)     = wait this many milliseconds
    // waitUntil(...)  = wait until this becomes true
    // race(a, b)      = run a and b together, stop as soon as either one finishes
    // sequential(...) = do the steps one after another, top to bottom

    // Shoots ONE ball.
    private Command shootOne() {

        return sequential(

                // open the stopper and wait until it is out of the way
                instant(() -> stopperServo.setPosition(STOPPER_OPEN_POS)),
                waitMs(OPEN_WAIT_MS),

                // push one ball into the flywheel
                instant(() -> setTransfer(FEED_POWER)),
                waitMs(FEED_MS),

                // pull the next ball back off the stopper
                instant(() -> setTransfer(PULLBACK_POWER)),
                waitMs(PULLBACK_MS),
                instant(() -> setTransfer(0)),

                // close the stopper
                instant(() -> stopperServo.setPosition(STOPPER_CLOSED_POS)),
                instant(() -> closedTimer.reset()),

                // stay closed at least MIN_CLOSED_MS...
                waitUntil(() -> closedTimer.milliseconds() >= MIN_CLOSED_MS),

                // ...and until the flywheel is back to speed (or READY_TIMEOUT_MS passes)
                instant(() -> steadyTimer.reset()),
                race(
                        waitUntil(() -> shooterReady()),
                        waitMs(READY_TIMEOUT_MS)
                )
        );
    }

    // Shoots all the balls. To shoot more or fewer, add or remove a shootOne() line.
    private Command shootBalls() {

        return sequential(

                // stopper closed, transfer off
                instant(() -> stopperServo.setPosition(STOPPER_CLOSED_POS)),
                instant(() -> setTransfer(0)),

                // wait for the flywheel to be ready 
                instant(() -> steadyTimer.reset()),
                race(
                        waitUntil(() -> shooterReady()),
                        waitMs(READY_TIMEOUT_MS)
                ),

                shootOne(),
                shootOne(),
                shootOne(),
                shootOne(),

                instant(() -> setTransfer(0))
        );
    }

    // ==========================================
    // AUTONOMOUS ROUTINE
    // ==========================================

    // The whole auton: these jobs run one after another, top to bottom.
    public Command autoRoutine() {

        return sequential(

                // flywheel on for the first volley
                instant(() -> setShooterVelocity(SHOOT1_VELOCITY)),

                follow(follower, shoot1()),
                waitMs(SETTLE_MS),

                // shoot the first balls
                shootBalls(),

                // flywheel off for the pickup
                instant(() -> setShooterVelocity(0)),

                // transfer on, to pick up balls
                instant(() -> setTransfer(INTAKE_POWER)),

                follow(follower, path2()),

                // turn in place to face the pollen, then drive in to it
                turnTo(point2Turned),

                follow(follower, path3()),

                follow(follower, path4()),
                waitMs(INTAKE_PAUSE_MS),

                follow(follower, path5()),

                // turn in place to face the second hive
                turnTo(point5Turned),

                // flywheel on for the second volley, so it's ready when we get there
                instant(() -> setShooterVelocity(SHOOT2_VELOCITY)),

                follow(follower, path6()),

                follow(follower, shoot2()),
                waitMs(SETTLE_MS),

                // the new balls are pressed against the stopper. Pull them back off it, then stop the transfer.
                instant(() -> setTransfer(PULLBACK_POWER)),
                waitMs(PULLBACK_MS),
                instant(() -> setTransfer(0)),

                // shoot the new balls
                shootBalls(),

                // flywheel off
                instant(() -> setShooterVelocity(0))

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

        follower.setPose(start);

        follower.update();

        log = new CsvLog("auto_hamzast_v5", "x,y,speedL,speedR,speed,stopperPos,transferPower,battery,powerL,powerR");

        telemetry.addLine("HamzaSTv5 Ready");
        telemetry.addData("Log", log.status);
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

            // hold the flywheel speed
            bangBang();

            // save the pose every loop so teleop can pick it up (even if auton is stopped early)
            PoseHandoff.save(follower.pose());

            double vL = shooterLeft.getVelocity();
            double vR = shooterRight.getVelocity();
            log.row(follower.pose().x(), follower.pose().y(), vL, vR, (vL + vR) / 2.0,
                    stopperServo.getPosition(), transferLeft.getPower(),
                    hardwareMap.voltageSensor.iterator().next().getVoltage(),
                    shooterLeft.getPower(), shooterRight.getPower());

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            telemetry.addData("Shooter Speed", shooterSpeed());
            telemetry.addData("Target Speed", flywheelTarget);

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

        log.close();
    }


    // The paths. Each one is a straight line from one spot to the next.
    // .constant(spot) = face the way that spot says for the whole drive.
    public Path shoot1() {

        return Paths.line(start, shoot1)
                .linear(start, shoot1);
    }

    public Path path2() {

        return Paths.line(shoot1, point2)
                .constant(point2);
    }

    public Path path3() {

        return Paths.line(point2, point3)
                .constant(point3);
    }

    public Path path4() {

        return Paths.line(point3, point4)
                .constant(point4);
    }

    public Path path5() {

        return Paths.line(point4, point5)
                .constant(point5);
    }

    public Path path6() {

        return Paths.line(point5, point6)
                .constant(point6);
    }

    public Path shoot2() {

        return Paths.line(point6, shoot2)
                .constant(shoot2);
    }
}
