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
 * HamzaSTFullShootingChanges = HamzaSTFull (same route), with the new shooting from HamzaSTShootingChanges:
 *   1. drives to the shooting spot and shoots 4 balls
 *   2. drives into flower 1 with the flower bar down, intakes, backs out, lifts the bar
 *   3. drives to the second shooting spot and shoots 4 balls
 *   4. parks
 * At 25 seconds, if it's not done, it stops everything and drives straight to the parking spot.
 *
 * Shooting: bang-bang flywheel that starts spinning at the start of the auton, a short gentle push to move the
 * next ball up (no constant push), stopper open 100 ms per ball, closed at least 500 ms between balls.
 * The robot's position is saved for teleop (PoseHandoff).
 */
@Autonomous(name = "HamzaSTFullShootingChanges", group = "Autonomous")
public class HamzaSTFullShootingChanges extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ==========================================
    // FLOWER SETTINGS
    // ==========================================

    private static final double INTAKE_POWER = -1.0;     // pulls pollen in at a flower
    private static final double INTAKE_MS = 1500;        // how long the intake runs at a flower

    private static final double FLOWER_UP_POS = 1.0;
    private static final double FLOWER_DOWN_POS = 0.6;
    private static final double FLOWER_MOVE_MS = 750;    // time for the bar to get there

    // FLOWER 1 TUNING (inches). Both are added to the flower-1 spots below.
    // FLOWER1_Y_SHIFT: bigger = the robot lines up higher on the field (+y). Negative = lower. 0 = original spot.
    private static final double FLOWER1_Y_SHIFT = 1;
    // FLOWER1_LESS_DEEP: bigger = the robot stops sooner (less deep into the flower). Negative = deeper. 0 = original.
    private static final double FLOWER1_LESS_DEEP = 1;

    // Pedro says a path is done when it's CLOSE, but the robot can still be turning a few degrees.
    // Wait this long at each shooting spot before shooting.
    private static final double SETTLE_MS = 300;

    // at this many seconds: stop everything and drive straight to the parking spot
    private static final double PARK_OVERRIDE_SECONDS = 25.0;

    // Spots on the field: (x, y, direction the robot faces in degrees). The paths at the bottom connect them.
    private final Pose start = poseFactory.of(59.1766, 9.6788, 90);
    private final Pose path1 = poseFactory.of(59.1426, 21.0726, 90);
    private final Pose shootStart = poseFactory.of(59.1426, 21.0726, 90);
    private final Pose shoot = poseFactory.of(59.1996, 23.3535, 90);
    private final Pose downStart = poseFactory.of(59.1996, 23.3535, 90);
    private final Pose down = poseFactory.of(20.5804, 46.4442 + FLOWER1_Y_SHIFT, 180);
    private final Pose downControl1 = poseFactory.of(23.849, 13.5261, 0);
    private final Pose intakeStart = poseFactory.of(20.5804, 46.4442 + FLOWER1_Y_SHIFT, 180);
    private final Pose intake = poseFactory.of(11.5393 + FLOWER1_LESS_DEEP, 46.2952 + FLOWER1_Y_SHIFT, 180);
    private final Pose upStart = poseFactory.of(11.5393 + FLOWER1_LESS_DEEP, 46.2952 + FLOWER1_Y_SHIFT, 180);
    private final Pose up = poseFactory.of(20.2293, 46.5502 + FLOWER1_Y_SHIFT, 180);
    private final Pose point6Start = poseFactory.of(20.2293, 46.5502 + FLOWER1_Y_SHIFT, 180);
    private final Pose point6 = poseFactory.of(35.1929, 111.2548, 270);
    private final Pose point6Control1 = poseFactory.of(26.0752, 42.7741, 0);
    private final Pose shoot_2Start = poseFactory.of(35.1929, 111.2548, 270);
    private final Pose shoot_2 = poseFactory.of(59.1287, 120.6146, 270);
    private final Pose point12Start = poseFactory.of(58.4268, 120.6482, 270);
    private final Pose point12 = poseFactory.of(35.5764, 110.9249, 270);
    private final Pose point13Start = poseFactory.of(35.5764, 110.9249, 270);
    private final Pose point13 = poseFactory.of(14.7069, 78.1791, 270);
    private final Pose point13Control1 = poseFactory.of(30.0679, 69.4032, 0);
    private final Pose point14Start = poseFactory.of(14.7069, 78.1791, 270);
    private final Pose point14 = poseFactory.of(15.1548, 96.5199, 180);

    // ==========================================
    // SHOOTER SETTINGS (same as HamzaSTShootingChanges)
    // ==========================================

    // flywheel speed to shoot at (encoder ticks per second)
    private static final double TARGET_VELOCITY = 1450.0;

    // the flywheel is "ready" when its speed has stayed between TARGET - 20 and TARGET + 50 for STEADY_MS in a row
    private static final double READY_BELOW = 20;
    private static final double READY_ABOVE = 50;
    private static final double STEADY_MS = 100;

    // if the flywheel never gets ready, shoot anyway after this long, so the auton never gets stuck
    private static final double READY_TIMEOUT_MS = 2000;

    // stopper open + transfer pushing for FEED_MS = one ball
    private static final double FEED_MS = 100;
    private static final double FEED_POWER = -0.8;

    // after the stopper closes: a gentle push for STAGE_MS moves the next ball up to the stopper, then the transfer stops
    private static final double STAGE_POWER = -0.15;
    private static final double STAGE_MS = 250;

    // after each ball the stopper stays closed at least this long, so the flywheel can get back up to speed
    private static final double MIN_CLOSED_MS = 500;

    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS = 0.0;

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

    // stopwatches:
    private final ElapsedTime closedTimer = new ElapsedTime();   // how long the stopper has been closed since the last ball
    private final ElapsedTime steadyTimer = new ElapsedTime();   // how long the flywheel has been at the right speed
    private final ElapsedTime autoTimer = new ElapsedTime();     // time since START

    // the speed bang-bang is holding the flywheel at. 0 = flywheel off.
    private double flywheelTarget = 0;

    private Command autoCommand;
    private boolean parkOverrideStarted = false;

    private CsvLog log;

    // ==========================================
    // INITIALIZE
    // ==========================================

    // Runs once at INIT: finds the motors and servos, sets which way they spin, closes the stopper, lifts the flower bar.
    private void initializeHardware() {

        shooterLeft = hardwareMap.get(DcMotorEx.class, "sl");
        shooterRight = hardwareMap.get(DcMotorEx.class, "sr");

        transferLeft = hardwareMap.get(DcMotor.class, "tl");
        transferRight = hardwareMap.get(DcMotor.class, "tr");

        stopperServo = hardwareMap.get(Servo.class, "ss");

        flowerServo1 = hardwareMap.get(Servo.class, "f1");
        flowerServo2 = hardwareMap.get(Servo.class, "f2");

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
        flowerServo1.setDirection(Servo.Direction.FORWARD);
        flowerServo2.setDirection(Servo.Direction.REVERSE);

        stopperServo.setPosition(STOPPER_CLOSED_POS);
        setFlower(FLOWER_UP_POS);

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

    private void setFlower(double position) {
        flowerServo1.setPosition(position);
        flowerServo2.setPosition(position);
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
    // COMMANDS
    // ==========================================
    // instant(...)    = do this one thing right now
    // waitMs(...)     = wait this many milliseconds
    // waitUntil(...)  = wait until this becomes true
    // race(a, b)      = run a and b together, stop as soon as either one finishes
    // sequential(...) = do the steps one after another, top to bottom

    // Shoots ONE ball.
    private Command shootOne() {

        return sequential(

                // open the stopper and push one ball into the flywheel
                instant(() -> stopperServo.setPosition(STOPPER_OPEN_POS)),
                instant(() -> setTransfer(FEED_POWER)),
                waitMs(FEED_MS),

                // close the stopper
                instant(() -> stopperServo.setPosition(STOPPER_CLOSED_POS)),
                instant(() -> closedTimer.reset()),

                // gently move the next ball up to the stopper, then stop the transfer
                instant(() -> setTransfer(STAGE_POWER)),
                waitMs(STAGE_MS),
                instant(() -> setTransfer(0)),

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

                instant(() -> stopperServo.setPosition(STOPPER_CLOSED_POS)),

                // gently move the first ball up to the stopper, then stop the transfer
                instant(() -> setTransfer(STAGE_POWER)),
                waitMs(STAGE_MS),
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

    // Lowers the flower bar, drives into flower 1, intakes, backs out, lifts the bar.
    private Command flower1() {

        return sequential(

                follow(follower, down()),

                instant(() -> setFlower(FLOWER_DOWN_POS)),
                waitMs(FLOWER_MOVE_MS),

                follow(follower, intake()),

                instant(() -> setTransfer(INTAKE_POWER)),
                waitMs(INTAKE_MS),
                instant(() -> setTransfer(0)),

                follow(follower, up()),

                instant(() -> setFlower(FLOWER_UP_POS)),
                waitMs(FLOWER_MOVE_MS)
        );
    }

    // ==========================================
    // AUTONOMOUS ROUTINE
    // ==========================================

    // The whole auton: these jobs run one after another, top to bottom.
    public Command autoRoutine() {

        return sequential(

                // start spinning the flywheel now, so it's ready when we get to the shooting spot.
                // It stays on (between the two shootings too) until we park.
                instant(() -> setShooterVelocity(TARGET_VELOCITY)),

                // first shooting
                follow(follower, path1()),
                follow(follower, shoot()),
                waitMs(SETTLE_MS),
                shootBalls(),

                // flower 1
                flower1(),

                // second shooting
                follow(follower, path6()),
                follow(follower, shoot_2()),
                waitMs(SETTLE_MS),
                shootBalls(),

                // flywheel off, then park
                instant(() -> setShooterVelocity(0)),
                follow(follower, path12()),
                follow(follower, path13()),
                follow(follower, path14())
        );
    }

    // ==========================================
    // RUN AUTONOMOUS
    // ==========================================

    @Override
    public void runOpMode() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);   // sets up the 4 drive motors and the Pinpoint

        follower.setPose(start);

        follower.update();

        initializeHardware();

        log = new CsvLog("auto_hamzastfull_sc", "x,y,speedL,speedR,speed,stopperPos,transferPower,battery,powerL,powerR");

        telemetry.addLine("HamzaSTFullShootingChanges Ready. Press START.");
        telemetry.addData("Log", log.status);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        autoTimer.reset();

        // hand the whole auton to the scheduler...
        autoCommand = autoRoutine();
        schedule(autoCommand);

        // ...then loop until the auton ends. Each time around:
        while (opModeIsActive()) {

            // EMERGENCY PARK: at PARK_OVERRIDE_SECONDS, stop everything and drive straight to the parking spot
            if (!parkOverrideStarted && autoTimer.seconds() >= PARK_OVERRIDE_SECONDS) {

                parkOverrideStarted = true;

                Scheduler.cancel(autoCommand);

                setTransfer(0);
                setShooterVelocity(0);
                stopperServo.setPosition(STOPPER_CLOSED_POS);
                setFlower(FLOWER_UP_POS);

                follower.stop();

                Pose currentPose = follower.pose();

                if (currentPose.distance(point14) > 2) {

                    Path emergencyPark = Paths.line(currentPose, point14)
                            .linear(currentPose, point14);

                    schedule(follow(follower, emergencyPark));
                }
            }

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
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.addData("Autonomous Time", autoTimer.seconds());
            telemetry.addData("Emergency Park", parkOverrideStarted ? "ACTIVE" : "Not Active");

            telemetry.update();
        }

        setTransfer(0);

        stopperServo.setPosition(STOPPER_CLOSED_POS);

        setShooterVelocity(0);

        log.close();
    }

    // The paths. Each one goes from one spot to another (line = straight, curve = bends toward the control point).
    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path shoot() {
        return Paths.line(shootStart, shoot).linear(shootStart, shoot);
    }

    public Path down() {
        return Paths.curve(downStart, downControl1, down).linear(downStart, down);
    }

    public Path intake() {
        return Paths.line(intakeStart, intake).linear(intakeStart, intake);
    }

    public Path up() {
        return Paths.line(upStart, up).linear(upStart, up);
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }

    public Path shoot_2() {
        return Paths.line(shoot_2Start, shoot_2).linear(shoot_2Start, shoot_2);
    }

    public Path path12() {
        return Paths.line(point12Start, point12).linear(point12Start, point12);
    }

    public Path path13() {
        return Paths.curve(point13Start, point13Control1, point13).linear(point13Start, point13);
    }

    public Path path14() {
        return Paths.line(point14Start, point14).linear(point14Start, point14);
    }
}
