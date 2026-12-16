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
 * HamzaSTv7a = HamzaSTv7 with the R2 shooting from AutonShootTest3 (test 5: open + pull-back).
 * The only change: after each push, the transfer pulls the next ball back a little,
 * so it can't roll into the flywheel by itself.
 *
 * HamzaSTv7 = HamzaSTv6c (the best of the v6 batch) with a new, shorter ending:
 * after the third volley it drives a short way to park (2 paths), instead of back down the field (4 paths).
 *
 * The shooting is the v6c kind: the stopper opens ONCE per volley and stays open.
 * Each ball is one short push of the transfer. The robot waits for the flywheel to be back at speed
 * between pushes.
 *
 * The 3-volley route with intake, turning in place, and pauses:
 *   1. shoots 4 balls from the start spot (shoot1)
 *   2. drives to the pollen with the transfer running, waits there, backs out
 *   3. drives up the field to the second hive and shoots 4 balls (shoot2)
 *   4. drives to the wait spot with the transfer running, waits there, backs out
 *   5. shoots 4 balls at the second hive again (shoot3)
 *   6. drives a short way over and parks
 *
 * The robot never turns while it drives. It stops, turns in place, then drives (4 turns).
 *
 * The shooting:
 *   - BANG-BANG flywheel: every loop, full power if slower than the target, no power if faster.
 *   - wait for the flywheel, open the stopper, wait for it to get out of the way
 *   - for each ball: push it, pull the next ball back, stop the transfer, wait for the flywheel to be back at speed
 *   - close the stopper
 * To shoot more or fewer balls: add or remove a pushOne() line in shootBalls().
 * The flower bar goes down at the second hive and back up after the third volley.
 * TUNE at INIT with the gamepad: the flower bar down position, and how deep the robot drives into the flower.
 * The robot's position is saved for teleop (PoseHandoff).
 */
@Autonomous(name = "HamzaSTv7a", group = "Autonomous")
public class HamzaSTv7a extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // how deep the robot drives into the flower: the y of the wait spot. Bigger = deeper.
    // TUNE at INIT with the gamepad: D-pad RIGHT = deeper, D-pad LEFT = less deep, 0.5 inch per press.
    private double flowerDepthY = 128.0;
    private static final double FLOWER_DEPTH_MIN_Y = 120.0;   // the D-pad can't go past these
    private static final double FLOWER_DEPTH_MAX_Y = 132.0;

    // Spots on the field: (x, y, direction the robot faces in degrees). The paths at the bottom connect them.
    private final Pose start = poseFactory.of(58.1726, 10.0109, 90);
    private final Pose shoot1 = poseFactory.of(58.2911, 9.9503, 90);
    private final Pose point2 = poseFactory.of(47.1359, 14.656, 90);
    private final Pose point3 = poseFactory.of(19.115, 8.5346, 180);
    private final Pose point42000 = poseFactory.of(8.8218, 8.3126, 180);
    private final Pose point5 = poseFactory.of(33.5857, 17.1786, 180);
    private final Pose point6 = poseFactory.of(34.3781, 104.5998, 270);
    private final Pose shoot2 = poseFactory.of(58.2555, 125.9181, 270);
    private final Pose point8 = poseFactory.of(46.546, 115.5061, 270);
    private Pose waitSpot;   // made after INIT, from flowerDepthY
    private final Pose point10 = poseFactory.of(46.5959, 115.5602, 90.1384);
    private final Pose shoot3 = poseFactory.of(58.1197, 126.0183, 270);
    private final Pose point12 = poseFactory.of(34.4382, 108.2522, 270);
    private final Pose point13 = poseFactory.of(14.8071, 108.1695, 270);

    // The turning spots. Each one is the same place as a spot above, but facing the way the NEXT drive needs.
    // The robot turns in place to it before it drives on.
    private final Pose point2Turned = poseFactory.of(47.1359, 14.656, 180);      // face the pollen
    private final Pose point5Turned = poseFactory.of(33.5857, 17.1786, 270);     // face the second hive
    private final Pose point8Turned = poseFactory.of(46.546, 115.5061, 90);      // face the wait spot
    private final Pose point10Turned = poseFactory.of(46.5959, 115.5602, 270);   // face the second hive again

    // ==========================================
    // ROUTE SETTINGS
    // ==========================================

    // the robot can still be turning a little when a path ends. Wait this long at the shooting spot before shooting.
    private static final double SETTLE_MS = 300;

    // the turn is done when the robot is within this many degrees of where it should face
    private static final double TURN_CLOSE_DEGREES = 5;

    // if the turn never gets that close, drive anyway after this long, so the auton never gets stuck
    private static final double TURN_TIMEOUT_MS = 2000;

    // transfer power while picking up balls
    private static final double INTAKE_POWER = -1.0;

    // how long to sit at the pollen (point42000). 0 = no wait.
    private static final double INTAKE_PAUSE_MS = 1500;

    // how long to sit at the wait spot. 0 = no wait.
    private static final double WAIT_SPOT_PAUSE_MS = 1500;

    // ==========================================
    // SHOOTER SETTINGS
    // ==========================================

    // flywheel speed for each volley (encoder ticks per second). The two spots are different distances
    // from their hives, so each one has its own number. TUNE both.
    private static final double SHOOT1_VELOCITY = 1450.0;   // first volley, from the start spot
    private static final double SHOOT2_VELOCITY = 1450.0;   // second and third volleys, at the second hive

    // the flywheel is "ready" when its speed has stayed between target - 20 and target + 50 for STEADY_MS in a row
    private static final double READY_BELOW = 20;
    private static final double READY_ABOVE = 50;
    private static final double STEADY_MS = 100;

    // if the flywheel never gets ready, shoot anyway after this long, so the auton never gets stuck
    private static final double READY_TIMEOUT_MS = 3000;

    // after the stopper opens, wait this long before pushing, so the stopper is fully out of the way
    private static final double OPEN_WAIT_MS = 150;

    // then the transfer pushes for FEED_MS. That sends one ball into the flywheel.
    // A ball goes short? Raise it (try 140). Two balls on one push? Lower it.
    private static final double FEED_MS = 100;
    private static final double FEED_POWER = -0.8;

    // after each push, wait this long before checking the flywheel speed.
    // The ball takes a moment to reach the wheel and slow it down. Without this wait the check could pass too early.
    private static final double AFTER_PUSH_MS = 150;

    // the transfer runs backward this long: after each push, and before a volley of picked-up balls
    private static final double PULLBACK_MS = 80;
    private static final double PULLBACK_POWER = 0.3;


    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS = 0.0;

    private static final double FLOWER_UP_POS = 1.0;

    // where the flower bar goes when it is down. TUNE at INIT with the gamepad:
    // D-pad UP / DOWN changes it by 0.02, hold the BOTTOM button (cross / A) to see it.
    private double flowerDownPos = 0.64;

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

    // stopwatch: how long the flywheel has been at the right speed
    private final ElapsedTime steadyTimer = new ElapsedTime();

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

    private void setFlower(double position) {
        flowerServo1.setPosition(position);
        flowerServo2.setPosition(position);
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

    // Pushes ONE ball into the flywheel. The stopper is already open.
    private Command pushOne() {

        return sequential(

                // push one ball
                instant(() -> setTransfer(FEED_POWER)),
                waitMs(FEED_MS),

                // pull the next ball back, so it can't roll into the flywheel by itself. Then stop the transfer.
                instant(() -> setTransfer(PULLBACK_POWER)),
                waitMs(PULLBACK_MS),
                instant(() -> setTransfer(0)),

                // give the ball time to reach the flywheel...
                waitMs(AFTER_PUSH_MS),

                // ...then wait until the flywheel is back to speed (or READY_TIMEOUT_MS passes)
                instant(() -> steadyTimer.reset()),
                race(
                        waitUntil(() -> shooterReady()),
                        waitMs(READY_TIMEOUT_MS)
                )
        );
    }

    // Shoots all the balls. To shoot more or fewer, add or remove a pushOne() line.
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

                // open the stopper and wait until it is out of the way. It stays open for the whole volley.
                instant(() -> stopperServo.setPosition(STOPPER_OPEN_POS)),
                waitMs(OPEN_WAIT_MS),

                pushOne(),
                pushOne(),
                pushOne(),
                pushOne(),

                // close the stopper
                instant(() -> stopperServo.setPosition(STOPPER_CLOSED_POS))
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

                // first volley
                shootBalls(),

                // flywheel off for the trip to the pollen
                instant(() -> setShooterVelocity(0)),

                // transfer on, to pick up balls
                instant(() -> setTransfer(INTAKE_POWER)),

                follow(follower, path2()),

                // turn in place to face the pollen, drive in to it, and wait there
                turnTo(point2Turned),
                follow(follower, path3()),
                follow(follower, path42000()),
                waitMs(INTAKE_PAUSE_MS),

                follow(follower, path5()),

                // turn in place to face the second hive
                turnTo(point5Turned),

                // flywheel on for the second volley, so it's ready when we get there
                instant(() -> setShooterVelocity(SHOOT2_VELOCITY)),

                follow(follower, path6()),
                follow(follower, shoot2()),
                instant(() -> setFlower(flowerDownPos)),
                waitMs(SETTLE_MS),

                // the new balls are pressed against the stopper. Pull them back off it, then stop the transfer.
                instant(() -> setTransfer(PULLBACK_POWER)),
                waitMs(PULLBACK_MS),
                instant(() -> setTransfer(0)),

                // second volley
                shootBalls(),

                // transfer on again, to pick up balls at the wait spot. The flywheel stays on.
                instant(() -> setTransfer(INTAKE_POWER)),

                follow(follower, path8()),

                // turn in place to face the wait spot, drive in to it, and wait there
                turnTo(point8Turned),
                follow(follower, waitPath()),
                waitMs(WAIT_SPOT_PAUSE_MS),

                // back out
                follow(follower, path10()),

                // turn in place to face the second hive again
                turnTo(point10Turned),

                follow(follower, shoot3()),
                waitMs(SETTLE_MS),

                // the new balls are pressed against the stopper. Pull them back off it, then stop the transfer.
                instant(() -> setTransfer(PULLBACK_POWER)),
                waitMs(PULLBACK_MS),
                instant(() -> setTransfer(0)),

                // third volley
                shootBalls(),

                // flywheel off
                instant(() -> setShooterVelocity(0)),

                follow(follower, path12()),
                instant(() -> setFlower(FLOWER_UP_POS)),
                follow(follower, path13())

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

        log = new CsvLog("auto_hamzast_v7a", "x,y,speedL,speedR,speed,stopperPos,transferPower,battery,powerL,powerR");

        // INIT tuning: set the flower down position and the flower depth before pressing START.
        boolean lastUp = false;
        boolean lastDown = false;
        boolean lastLeft = false;
        boolean lastRight = false;

        while (!isStarted() && !isStopRequested()) {

            // one step per press
            if (gamepad1.dpad_up && !lastUp) flowerDownPos = Math.min(1.0, flowerDownPos + 0.02);
            if (gamepad1.dpad_down && !lastDown) flowerDownPos = Math.max(0.0, flowerDownPos - 0.02);
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            if (gamepad1.dpad_right && !lastRight) flowerDepthY = Math.min(FLOWER_DEPTH_MAX_Y, flowerDepthY + 0.5);
            if (gamepad1.dpad_left && !lastLeft) flowerDepthY = Math.max(FLOWER_DEPTH_MIN_Y, flowerDepthY - 0.5);
            lastRight = gamepad1.dpad_right;
            lastLeft = gamepad1.dpad_left;

            // hold the bottom button to move the bar down and look at it. Let go and it goes back up.
            if (gamepad1.cross) setFlower(flowerDownPos);
            else setFlower(FLOWER_UP_POS);

            telemetry.addLine("HamzaSTv7a Ready");
            telemetry.addData("Log", log.status);
            telemetry.addData("Flower down pos (D-pad U/D)", "%.2f", flowerDownPos);
            telemetry.addLine("Hold BOTTOM button (cross / A) to see it");
            telemetry.addData("Flower depth y (D-pad R = deeper, L = less)", "%.1f", flowerDepthY);
            telemetry.update();
        }

        // bar back up before the auton starts
        setFlower(FLOWER_UP_POS);

        // the wait spot uses the depth that was just tuned
        waitSpot = poseFactory.of(46.5628, flowerDepthY, 90);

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
    // .reverseTangent() = drive backward along the line.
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

    public Path path42000() {

        return Paths.line(point3, point42000)
                .constant(point42000);
    }

    public Path path5() {

        return Paths.line(point42000, point5)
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

    public Path path8() {

        return Paths.line(shoot2, point8)
                .constant(point8);
    }

    public Path waitPath() {

        return Paths.line(point8, waitSpot)
                .constant(waitSpot);
    }

    public Path path10() {

        return Paths.line(waitSpot, point10)
                .reverseTangent();
    }

    public Path shoot3() {

        return Paths.line(point10, shoot3)
                .constant(shoot3);
    }

    public Path path12() {

        return Paths.line(shoot3, point12)
                .constant(point12);
    }

    public Path path13() {

        return Paths.line(point12, point13)
                .constant(point13);
    }
}
