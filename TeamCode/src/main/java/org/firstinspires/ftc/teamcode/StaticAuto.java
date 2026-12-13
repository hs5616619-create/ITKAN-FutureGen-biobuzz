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

/*
 * Static shooter auto (no turret). The shooting code is copied from FrontSingleShootingChanges (one ball at a time).
 *  - the transfer motors (intake) run the whole auto, and come back on right after every shooting step
 *  - flower bar: DOWN at the start, UP after path2, DOWN again after shot 2 and stays down
 *  - shots happen at the END of: shoot1, shoot2, shoot3, shoot4
 *  - INIT tuning (before START): D-pad UP/DOWN = flywheel target, D-pad LEFT/RIGHT = feed time, SQUARE = stage power
 */
@Autonomous(name = "Static Auto", group = "Autonomous")
public class StaticAuto extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---- poses (your path) ----
    private final Pose start = poseFactory.of(58.7767, 9.0774, 90);
    private final Pose shoot1 = poseFactory.of(58.776, 8.9078, 90);
    private final Pose point2 = poseFactory.of(24.0573, 10.4294, 180);
    private final Pose point2Control1 = poseFactory.of(29.1468, 28.5212, 0);
    private final Pose intake1 = poseFactory.of(10.9635, 9.6468, 180);
    private final Pose shoot2 = poseFactory.of(58.8691, 20.57, 90);
    private final Pose intake2 = poseFactory.of(12.8048, 46.6252, 180);
    private final Pose point6 = poseFactory.of(22.8685, 46.1722, 270);
    private final Pose shoot3 = poseFactory.of(57.951, 117.6902, 270);
    private final Pose shoot3Control1 = poseFactory.of(39.4796, 137.743, 0);
    private final Pose intake3 = poseFactory.of(46.8011, 127.2506, 90);
    private final Pose shoot4 = poseFactory.of(57.326, 117.605, 270);
    private final Pose point10 = poseFactory.of(31.7401, 117.8071, 0);
    private final Pose point11 = poseFactory.of(29.7138, 61.6475, 0);
    private final Pose point12 = poseFactory.of(10.5, 61.5149, 0);
    private final Pose point13 = poseFactory.of(10.5, 87.3839, 0);

    // ==========================================
    // SHOOTER SETTINGS - COPIED FROM FrontSingleShootingChanges
    // ==========================================

    private static final double TRANSFER_POWER = -1.0;   // pulls pollen in; also the intake power for the whole auto
    private static final double INTAKE_POWER = TRANSFER_POWER;

    private double target = 1300;   // encoder ticks per second (your change: 1350). TUNE during INIT: D-pad UP/DOWN +/-25
    private double targetm = 1400;
    private static final double STEADY_MS = 150;                  // flywheel must stay in range this long
    private static final double SETTLE_MS = 300;                  // wait at each shooting spot so the robot stops turning. 0 = off

    // Same as HamzaTeli2 (swapped: 0.5 blocks, 0.0 lets pollen through). TUNE with ServoTuner.
    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS   = 0.0;

    // ---- ONE BALL AT A TIME ----
    // Each ball waits until the flywheel is in range and steady, then gets its own short feed.
    private static final double READY_BELOW     = 30;    // fire only at >= target - 30
    private static final double READY_ABOVE     = 50;    //       and <= target + 50
    private static final double BALL_TIMEOUT_MS = 1500;  // fire anyway if it never gets steady (don't stall auton)
    private static final double BACKOFF_MS      = 150;   // stopper open, back the ball off it so it can swing
    private static final double BACKOFF_POWER   = 0.3;   // opposite of TRANSFER_POWER
    private double feedMs = 100;    // one ball. 2 balls at once: lower. Ball stays: raise. TUNE during INIT: D-pad L/R +/-10
    private static final double COOLDOWN_MS     = 500;   // stopper closed; the speed dip shows up ~0.4 s after a shot
    private double stagePower = -0.3;  // gentle push of the next ball to the closed stopper. 0 = off. TUNE during INIT: SQUARE cycles

    // ---- flower bar ----
    private static final double FLOWER_UP_POS = 1.0;
    private static final double FLOWER_DOWN_POS = 0.6;

    // ==========================================
    // HARDWARE
    // ==========================================

    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo flowerServo1, flowerServo2;
    private Servo stopperServo;
    private final ElapsedTime steadyTimer = new ElapsedTime();

    // ==========================================
    // AUTONOMOUS SHOOTING (one ball at a time)
    // ==========================================

    // wait for the robot to stop turning, then shoot 3 balls.
    // To shoot more or fewer balls, add or remove a shootOne() line.
    Command shootBalls() {
        return sequential(
                waitMs(SETTLE_MS),
                instant(() -> setShooterVelocity(target)),
                shootOne(),
                shootOne(),
                shootOne(),
                instant(() -> setTransfer(INTAKE_POWER)),   // ONE CHANGE: intake goes back on instead of off
                instant(() -> setShooterPower(0))
        );
    }

    Command shootBa() {
        return sequential(
                waitMs(SETTLE_MS),
                instant(() -> setShooterVelocity(targetm)),
                shootOne(),
                shootOne(),
                shootOne(),
                instant(() -> setTransfer(INTAKE_POWER)),   // ONE CHANGE: intake goes back on instead of off
                instant(() -> setShooterPower(0))
        );
    }

    Command shootOne() {
        return sequential(
                instant(() -> setTransfer(stagePower)),
                instant(() -> steadyTimer.reset()),
                race(waitUntil(() -> shooterReady()), waitMs(BALL_TIMEOUT_MS)),
                instant(() -> stopperServo.setPosition(STOPPER_OPEN_POS)),
                instant(() -> setTransfer(BACKOFF_POWER)),
                waitMs(BACKOFF_MS),
                instant(() -> setTransfer(TRANSFER_POWER)),
                waitMs(feedMs),
                instant(() -> stopperServo.setPosition(STOPPER_CLOSED_POS)),
                instant(() -> setTransfer(stagePower)),
                waitMs(COOLDOWN_MS)
        );
    }

    // True once the speed has stayed between target - READY_BELOW and target + READY_ABOVE for STEADY_MS.
    private boolean shooterReady() {
        double speed = shooterSpeed();
        if (speed < target - READY_BELOW || speed > target + READY_ABOVE) {
            steadyTimer.reset();
        }
        return steadyTimer.milliseconds() >= STEADY_MS;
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

    // ==========================================
    // AUTONOMOUS ROUTINE
    // ==========================================

    public Command autoRoutine() {

        return sequential(

                // intake ON (never turned off) and flower bar DOWN
                instant(() -> { setFlower(FLOWER_DOWN_POS); setTransfer(INTAKE_POWER); }),

                follow(follower, shoot1()),
                shootBalls(),                                    // shot 1

                follow(follower, path2()),
                instant(() -> setFlower(FLOWER_UP_POS)),         // after path 2: flower bar UP

                follow(follower, intake1()),
                waitMs(1500),
                follow(follower, shoot2()),
                shootBalls(),                                    // shot 2
                instant(() -> setFlower(FLOWER_DOWN_POS)),       // after shot 2: flower bar DOWN for the rest

                follow(follower, intake2()),
                waitMs(1000),
                follow(follower, path6()),
                follow(follower, shoot3()),
                shootBalls(),                                    // shot 3

                follow(follower, intake3()),
                waitMs(1000),
                follow(follower, shoot4()),
                shootBalls(),                                    // shot 4

                follow(follower, path10()),
                follow(follower, path11()),
                follow(follower, path12()),
                follow(follower, path13())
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

        transferLeft  = hardwareMap.get(DcMotor.class, "tl");
        transferRight = hardwareMap.get(DcMotor.class, "tr");
        shooterLeft   = hardwareMap.get(DcMotorEx.class, "sl");
        shooterRight  = hardwareMap.get(DcMotorEx.class, "sr");
        flowerServo1  = hardwareMap.get(Servo.class, "f1");
        flowerServo2  = hardwareMap.get(Servo.class, "f2");
        stopperServo  = hardwareMap.get(Servo.class, "ss");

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

        transferLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        stopperServo.setPosition(STOPPER_CLOSED_POS);
        setFlower(FLOWER_UP_POS);   // starts up; the routine puts it down when the auto starts
        setTransfer(0);

        // INIT tuning: set these before pressing START (the routine is built after START, so it uses them).
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false, lastSquare = false;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_up && !lastUp)       target += 25;
            if (gamepad1.dpad_down && !lastDown)   target -= 25;
            if (gamepad1.dpad_right && !lastRight) feedMs += 10;
            if (gamepad1.dpad_left && !lastLeft)   feedMs = Math.max(20, feedMs - 10);
            if (gamepad1.square && !lastSquare)    stagePower = stagePower <= -0.29 ? 0 : Math.round((stagePower - 0.1) * 10) / 10.0;
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down; lastLeft = gamepad1.dpad_left;
            lastRight = gamepad1.dpad_right; lastSquare = gamepad1.square;
            telemetry.addLine("Static Auto Ready. Press START.");
            telemetry.addData("Flywheel target (D-pad U/D)", "%.0f", target);
            telemetry.addData("FEED_MS (D-pad L/R)", "%.0f", feedMs);
            telemetry.addData("STAGE_POWER (SQUARE)", "%.2f", stagePower);
            telemetry.update();
        }

        waitForStart();

        if (isStopRequested()) return;

        schedule(autoRoutine());

        while (opModeIsActive()) {

            follower.update();

            Scheduler.execute();

            // save the pose every loop so teleop can pick it up (even if auton is stopped early)
            PoseHandoff.save(follower.pose());

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("shooter speed", shooterSpeed());
            telemetry.addData("target", target);

            if (follower.currentPath() != null) {

                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        setTransfer(0);
        setShooterPower(0);
        stopperServo.setPosition(STOPPER_CLOSED_POS);
    }

    // ---- your paths (each starts where the last one ended) ----
    public Path shoot1() { return Paths.line(start, shoot1).linear(start, shoot1); }
    public Path path2() { return Paths.curve(shoot1, point2Control1, point2).linear(shoot1, point2); }
    public Path intake1() { return Paths.line(point2, intake1).linear(point2, intake1); }
    public Path shoot2() { return Paths.line(intake1, shoot2).linear(intake1, shoot2); }
    public Path intake2() { return Paths.line(shoot2, intake2).linear(shoot2, intake2); }
    public Path path6() { return Paths.line(intake2, point6).linear(intake2, point6); }
    public Path shoot3() { return Paths.curve(point6, shoot3Control1, shoot3).linear(point6, shoot3); }
    public Path intake3() { return Paths.line(shoot3, intake3).linear(shoot3, intake3); }
    public Path shoot4() { return Paths.line(intake3, shoot4).linear(intake3, shoot4); }
    public Path path10() { return Paths.line(shoot4, point10).linear(shoot4, point10); }
    public Path path11() { return Paths.line(point10, point11).constant(point11); }
    public Path path12() { return Paths.line(point11, point12).constant(point12); }
    public Path path13() { return Paths.line(point12, point13).constant(point13); }
}