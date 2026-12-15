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
 * HamzaSTv3a = HamzaSTv3, but the robot TURNS IN PLACE to face the pollen first, and only then drives to it.
 * (In v3 it turned while it was driving.)
 *
 * The StaticAuto2 route, with the HamzaSTv2c shooting:
 *   1. drives forward to the shooting spot and shoots 4 balls
 *   2. turns in place to face the pollen, then drives to the intake spot and waits there with the transfer running, to pick up more balls
 *   3. drives back to the shooting spot and shoots 4 balls again
 *   4. drives away and parks
 *
 * The shooting is test D ("clear pulses") from AutonShootTest2:
 *   - BANG-BANG flywheel: every loop, full power if slower than the target, no power if faster.
 *   - The flywheel spins from the START of the auton until the second set of balls is shot.
 *   - Nothing touches the stopper while it moves. For each ball:
 *       open the stopper and wait for it to get out of the way,
 *       push one ball,
 *       pull the next ball back off the stopper,
 *       close the stopper.
 * To shoot more or fewer balls: add or remove a shootOne() line in shootBalls().
 * The flower bar stays up the whole time. The robot's position is saved for teleop (PoseHandoff).
 */
@Autonomous(name = "HamzaSTv3a", group = "Autonomous")
public class HamzaSTv3a extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Spots on the field: (x, y, direction the robot faces in degrees). The paths at the bottom connect them.
    private final Pose start = poseFactory.of(58.7589, 7.9548, 90);
    private final Pose shoot1 = poseFactory.of(58.6856, 15.8838, 90);
    private final Pose point2Start = poseFactory.of(58.6856, 15.8838, 90);
    // same spot as point2Start, but facing the pollen (180). The robot turns to this before it drives.
    private final Pose turnToPollen = poseFactory.of(58.6856, 15.8838, 180);
    private final Pose point2 = poseFactory.of(28.1514, 9.5303, 180);
    private final Pose point2Control1 = poseFactory.of(26.6562, 35.9632, 0);
    private final Pose intakePause = poseFactory.of(10.0643, 9.7584, 180);
    private final Pose point4 = poseFactory.of(27.5955, 9.5866, 180);
    private final Pose shoot2Start = poseFactory.of(27.5955, 9.5866, 180);
    private final Pose shoot2 = poseFactory.of(58.271, 15.8846, 90);
    private final Pose shoot2Control1 = poseFactory.of(26.2743, 36.2067, 0);
    private final Pose point6 = poseFactory.of(17.0224, 48.2348, 90);
    private final Pose point7Start = poseFactory.of(17.0224, 48.2348, 90);
    private final Pose point7 = poseFactory.of(12.4581, 99.9989, 90);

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

    // how long to sit at the intake spot
    private static final double INTAKE_PAUSE_MS = 1500;

    // ==========================================
    // SHOOTER SETTINGS
    // ==========================================

    // flywheel speed to shoot at (encoder ticks per second)
    private static final double TARGET_VELOCITY = 1475.0;

    // the flywheel is "ready" when its speed has stayed between TARGET - 20 and TARGET + 50 for STEADY_MS in a row
    private static final double READY_BELOW = 20;
    private static final double READY_ABOVE = 50;
    private static final double STEADY_MS = 100;

    // if the flywheel never gets ready, shoot anyway after this long, so the auton never gets stuck
    private static final double READY_TIMEOUT_MS = 2000;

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

        if (speed < TARGET_VELOCITY - READY_BELOW
                || speed > TARGET_VELOCITY + READY_ABOVE) {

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

                // wait for the flywheel to be ready (it has been spinning since the start of the auton)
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

                // start spinning the flywheel now, so it's ready when we get to the shooting spot
                instant(() -> setShooterVelocity(TARGET_VELOCITY)),

                follow(follower, shoot1()),
                waitMs(SETTLE_MS),

                // shoot the first balls
                shootBalls(),

                // transfer on, to pick up balls
                instant(() -> setTransfer(INTAKE_POWER)),

                // turn in place to face the pollen (or give up after TURN_TIMEOUT_MS)
                instant(() -> follower.hold(turnToPollen)),
                race(
                        waitUntil(() -> facing(turnToPollen)),
                        waitMs(TURN_TIMEOUT_MS)
                ),

                // now drive to the pollen, facing it the whole way
                follow(follower, path2()),

                follow(follower, intakePause()),
                waitMs(INTAKE_PAUSE_MS),

                follow(follower, path4()),

                follow(follower, shoot2()),
                waitMs(SETTLE_MS),

                // the new balls are pressed against the stopper. Pull them back off it, then stop the transfer.
                instant(() -> setTransfer(PULLBACK_POWER)),
                waitMs(PULLBACK_MS),
                instant(() -> setTransfer(0)),

                // shoot the new balls
                shootBalls(),

                // flywheel off
                instant(() -> setShooterVelocity(0)),

                follow(follower, path6()),

                follow(follower, path7())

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

        log = new CsvLog("auto_hamzast_v3a", "x,y,speedL,speedR,speed,stopperPos,transferPower,battery,powerL,powerR");

        telemetry.addLine("HamzaSTv3a Ready");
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


    // The paths. Each one goes from one spot to another (line = straight, curve = bends toward the control point).
    public Path shoot1() {

        return Paths.line(start, shoot1)
                .linear(start, shoot1);
    }

    public Path path2() {

        return Paths.curve(point2Start, point2Control1, point2)
                .constant(point2);
    }

    public Path intakePause() {

        return Paths.line(point2, intakePause)
                .constant(intakePause);
    }

    public Path path4() {

        return Paths.line(intakePause, point4)
                .constant(point4);
    }

    public Path shoot2() {

        return Paths.curve(shoot2Start, shoot2Control1, shoot2)
                .linear(shoot2Start, shoot2);
    }

    public Path path6() {

        return Paths.line(shoot2, point6)
                .constant(point6);
    }

    public Path path7() {

        return Paths.line(point7Start, point7)
                .linear(point7Start, point7);
    }
}
