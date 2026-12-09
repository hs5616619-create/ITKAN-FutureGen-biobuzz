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

// FrontSingleShootingChanges = FrontSingle with one-ball-at-a-time shooting (shootBalls / shootOne). Route unchanged.
@Autonomous(name = "FrontSingleShootingChangesYusuf", group = "Autonomous")
public class FrontSingleShootingChangesYusuf extends LinearOpMode {

    private static final double TRANSFER_POWER = -1.0;   // pulls pollen in (same as HamzaTeli's L2)
    private static final double INTAKE_MS = 1500;        // TUNE: how long intakeFor() runs at a flower

    private double target = 1500;   // encoder ticks per second. TUNE during INIT: D-pad UP/DOWN +/-25
    private static final double VELOCITY_TOLERANCE = 100;         // same as HamzaTeli2
    // must stay at speed this long before a ball goes. Was 150: the flywheel passed through the speed range
    // that fast while still speeding up, so ball 1 went out early.
    private static final double STEADY_MS = 400;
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
    private CsvLog log;

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.5076, 8.9767, 90);
    private final Pose path1 = poseFactory.of(58.4854, 20.1224, 90);
    private final Pose shootStart = poseFactory.of(58.4854, 20.1224, 90);
    private final Pose shoot = poseFactory.of(58.3205, 22.176, 90);
    private final Pose point3Start = poseFactory.of(58.3205, 22.176, 90);
    private final Pose point3 = poseFactory.of(13.0652, 82.0109, 0);
    private final Pose point3Control1 = poseFactory.of(18.8472, 38.6611, 0);
    private final Pose point4Start = poseFactory.of(13.0652, 82.0109, 0);
    private final Pose point4 = poseFactory.of(12.8414, 101.2518, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> setShooterVelocity(target)),   // spin up while driving, so the speed has settled before the first ball
                follow(follower, path1()),
                follow(follower, shoot()),
                waitMs(SETTLE_MS),   // let the robot stop turning before shooting
                shootBalls(),
                follow(follower, path3()),
                follow(follower, path4())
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


    // ---- ONE BALL AT A TIME (same idea as Meet2TeleopV3b) ----
    // The old shooting dumped all balls in 1.5 s: balls 2-3 left while the flywheel was still slowed down by ball 1.
    // Now each ball waits until the flywheel is 1570-1650 and steady, then gets its own short feed.
    private static final double READY_BELOW     = 30;    // fire only at >= target - 30
    private static final double READY_ABOVE     = 50;    //       and <= target + 50
    private static final double BALL_TIMEOUT_MS = 1500;  // fire anyway if it never gets steady (don't stall auton)
    private static final double BACKOFF_MS      = 150;   // stopper open, back the ball off it so it can swing
    private static final double BACKOFF_POWER   = 0.3;   // opposite of TRANSFER_POWER
    private double feedMs = 100;    // one ball. 2 balls at once: lower. Ball stays: raise. TUNE during INIT: D-pad L/R +/-10
    private static final double COOLDOWN_MS     = 500;   // stopper closed; the speed dip shows up ~0.4 s after a shot
    private double stagePower = -0.3;  // gentle push of the next ball to the closed stopper. 0 = off. TUNE during INIT: SQUARE cycles
    // TUNE: ball pushes past the CLOSED stopper = lower it

    Command shootBalls() {
        return sequential(
                instant(() -> setShooterVelocity(target)),
                shootOne(),
                shootOne(),
                shootOne(),
                shootOne(),
                instant(() -> setTransfer(0)),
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



    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);   // sets up the 4 drive motors and the Pinpoint
        follower.setPose(path1);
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

        log = new CsvLog("auto_frontsingle_sc_yusuf", "x,y,speedL,speedR,speed,stopperPos,transferPower,battery,target,feedMs,stagePower");
        telemetry.addData("Log", log.status);
        telemetry.update();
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
            telemetry.addData("Log", log.status);
            telemetry.addData("Flywheel target (D-pad U/D)", "%.0f", target);
            telemetry.addData("FEED_MS (D-pad L/R)", "%.0f", feedMs);
            telemetry.addData("STAGE_POWER (SQUARE)", "%.2f", stagePower);
            telemetry.update();
        }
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
            double vL = shooterLeft.getVelocity(), vR = shooterRight.getVelocity();
            log.row(follower.pose().x(), follower.pose().y(), vL, vR, (vL + vR) / 2.0, stopperServo.getPosition(),
                    transferLeft.getPower(), hardwareMap.voltageSensor.iterator().next().getVoltage(), target, feedMs, stagePower);
            PoseHandoff.save(follower.pose());   // skips the (0,0,0) read you can get when auton is stopped

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        setTransfer(0);
        setShooterPower(0);
        log.close();
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path shoot() {
        return Paths.line(shootStart, shoot).linear(shootStart, shoot);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }
}
