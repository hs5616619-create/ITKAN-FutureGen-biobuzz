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
 * HamzaSTv2c = HamzaST (same route), with new shooting:
 *   1. drives forward to the shooting spot (path1, then shoot)
 *   2. shoots 4 balls, one at a time (to change that: add or remove a shootOne() line in shootBalls())
 *   3. drives over to the flower area and parks (path3, then path4)
 *
 * The shooting is test D ("clear pulses") from AutonShootTest2:
 *   - BANG-BANG flywheel: every loop, full power if slower than the target, no power if faster.
 *   - The flywheel starts spinning at the START of the auton, so it's ready when the robot gets to the spot.
 *   - Nothing touches the stopper while it moves. For each ball:
 *       open the stopper and wait for it to get out of the way,
 *       push one ball,
 *       pull the next ball back off the stopper,
 *       close the stopper.
 *   - The transfer never pushes on a closed stopper.
 * The flower bar stays up the whole time. The robot's position is saved for teleop (PoseHandoff).
 */
@Autonomous(name = "HamzaSTv2c", group = "Autonomous")
public class HamzaSTv2c extends LinearOpMode {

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
    // SHOOTER SETTINGS
    // ==========================================

    // flywheel speed to shoot at (encoder ticks per second)
    private static final double TARGET_VELOCITY = 1450.0;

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

                follow(follower, path1()),

                follow(follower, shoot()),

                // shoot the balls before continuing
                shootBalls(),

                // flywheel off
                instant(() -> setShooterVelocity(0)),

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

        log = new CsvLog("auto_hamzast_v2c", "x,y,speedL,speedR,speed,stopperPos,transferPower,battery,powerL,powerR");

        telemetry.addLine("HamzaSTv2c Ready");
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
