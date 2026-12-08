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

// IFGAShootingChanges = IFGA with one-ball-at-a-time shooting (shootBalls / shootOne). Route unchanged.
@Autonomous(name = "IFGAShootingChanges", group = "Autonomous")
public class IFGAShootingChanges extends LinearOpMode {

    private static final double TRANSFER_POWER = -1.0;   // pulls pollen in (same as HamzaTeli's L2)
    private static final double INTAKE_MS = 1500;        // TUNE: how long intakeFor() runs at a flower

    private double target = 1600;   // encoder ticks per second. TUNE during INIT: D-pad UP/DOWN +/-25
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
    private CsvLog log;

    private final ElapsedTime autoTimer = new ElapsedTime();

    private Command autoCommand;
    private boolean parkOverrideStarted = false;

    private static final double PARK_OVERRIDE_SECONDS = 25.0;



    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.1766, 9.6788, 90);
    private final Pose path1 = poseFactory.of(59.1426, 21.0726, 90);
    private final Pose shootStart = poseFactory.of(59.1426, 21.0726, 90);
    private final Pose shoot = poseFactory.of(59.1996, 23.3535, 90);
    private final Pose downStart = poseFactory.of(59.1996, 23.3535, 90);
    private final Pose down = poseFactory.of(20.5804, 46.4442, 180);
    private final Pose downControl1 = poseFactory.of(23.849, 13.5261, 0);
    private final Pose intakeStart = poseFactory.of(20.5804, 46.4442, 180);
    private final Pose intake = poseFactory.of(11.5393, 46.2952, 180);
    private final Pose upStart = poseFactory.of(11.5393, 46.2952, 180);
    private final Pose up = poseFactory.of(20.2293, 46.5502, 180);
    private final Pose point6Start = poseFactory.of(20.2293, 46.5502, 180);
    private final Pose point6 = poseFactory.of(35.1929, 111.2548, 270);
    private final Pose point6Control1 = poseFactory.of(26.0752, 42.7741, 0);
    private final Pose shoot_2Start = poseFactory.of(35.1929, 111.2548, 270);
    private final Pose shoot_2 = poseFactory.of(59.1287, 120.6146, 270);
    private final Pose down_2Start = poseFactory.of(59.1287, 120.6146, 270);
    private final Pose down_2 = poseFactory.of(46.8352, 120.2467, 90);
    private final Pose intake_2Start = poseFactory.of(46.8352, 120.2467, 90);
    private final Pose intake_2 = poseFactory.of(46.7164, 130.1873, 90);
    private final Pose up_2Start = poseFactory.of(46.7164, 130.1873, 90);
    private final Pose up_2 = poseFactory.of(46.843, 120.4401, 90);
    private final Pose shoot_3Start = poseFactory.of(46.843, 120.4401, 90);
    private final Pose shoot_3 = poseFactory.of(58.4268, 120.6482, 270);
    private final Pose point12Start = poseFactory.of(58.4268, 120.6482, 270);
    private final Pose point12 = poseFactory.of(35.5764, 110.9249, 270);
    private final Pose point13Start = poseFactory.of(35.5764, 110.9249, 270);
    private final Pose point13 = poseFactory.of(14.7069, 78.1791, 270);
    private final Pose point13Control1 = poseFactory.of(30.0679, 69.4032, 0);
    private final Pose point14Start = poseFactory.of(14.7069, 78.1791, 270);
    private final Pose point14 = poseFactory.of(15.1548, 96.5199, 180);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, shoot()),
                waitMs(SETTLE_MS),   // let the robot stop turning before shooting
                shootBalls(),
                follow(follower, down()),
                lowerFlower(),
                follow(follower, intake()),
                intakeFor(INTAKE_MS),
                follow(follower, up()),
                liftFlower(),
                follow(follower, path6()),
                follow(follower, shoot_2()),
                waitMs(SETTLE_MS),   // let the robot stop turning before shooting
                shootBalls(),
                follow(follower, down_2()),
                lowerFlower(),
                follow(follower, intake_2()),
                intakeFor(INTAKE_MS),
                follow(follower, up_2()),
                liftFlower(),
                follow(follower, shoot_3()),
                waitMs(SETTLE_MS),   // let the robot stop turning before shooting
                shootBalls(),
                follow(follower, path12()),
                follow(follower, path13()),
                follow(follower, path14())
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
    private static final int    BALLS           = 3;     // shots per shootBalls(); an empty extra shot just costs ~1 s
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
        Command[] steps = new Command[BALLS + 2];
        steps[0] = instant(() -> setShooterVelocity(target));
        for (int i = 0; i < BALLS; i++) steps[i + 1] = shootOne();
        steps[BALLS + 1] = instant(() -> { setTransfer(0); setShooterPower(0); });
        return sequential(steps);
    }

    Command shootOne() {
        return sequential(
                instant(() -> { setTransfer(stagePower); steadyTimer.reset(); }),
                race(waitUntil(() -> shooterReady()), waitMs(BALL_TIMEOUT_MS)),
                instant(() -> { stopperServo.setPosition(STOPPER_OPEN_POS); setTransfer(BACKOFF_POWER); }),
                waitMs(BACKOFF_MS),
                instant(() -> setTransfer(TRANSFER_POWER)),
                waitMs(feedMs),
                instant(() -> { stopperServo.setPosition(STOPPER_CLOSED_POS); setTransfer(stagePower); }),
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



    //return steadyTimer.milliseconds() >= STEADY_MS;
    //}


    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);   // sets up the 4 drive motors and the Pinpoint
        follower.setPose(start);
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

        log = new CsvLog("auto_ifga_sc", "x,y,speedL,speedR,speed,stopperPos,transferPower,battery,target,feedMs,stagePower");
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

        if (isStopRequested()) return;

        autoTimer.reset();

        autoCommand = autoRoutine();
        schedule(autoCommand);

        while (opModeIsActive()) {

            // EMERGENCY PARKING: activate with 5 seconds remaining
            if (!parkOverrideStarted &&
                    autoTimer.seconds() >= PARK_OVERRIDE_SECONDS) {

                parkOverrideStarted = true;

                // Cancel the normal autonomous routine
                Scheduler.cancel(autoCommand);

                // Stop the mechanisms
                setTransfer(0);
                setShooterPower(0);
                stopperServo.setPosition(STOPPER_CLOSED_POS);
                setFlower(FLOWER_UP_POS);

                // Stop the old Pedro path
                follower.stop();

                // Get the robot's ACTUAL current position
                Pose currentPose = follower.pose();

                // Create a new path from the current position to the parking endpoint
                if (currentPose.distance(point14) > 2) {

                    Path emergencyPark = Paths.line(currentPose, point14)
                            .linear(currentPose, point14);

                    schedule(follow(follower, emergencyPark));
                }
            }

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

            telemetry.addData("Autonomous Time", autoTimer.seconds());
            telemetry.addData("Emergency Park",
                    parkOverrideStarted ? "ACTIVE" : "Not Active");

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

    public Path down_2() {
        return Paths.line(down_2Start, down_2).linear(down_2Start, down_2);
    }

    public Path intake_2() {
        return Paths.line(intake_2Start, intake_2).linear(intake_2Start, intake_2);
    }

    public Path up_2() {
        return Paths.line(up_2Start, up_2).linear(up_2Start, up_2);
    }

    public Path shoot_3() {
        return Paths.line(shoot_3Start, shoot_3).linear(shoot_3Start, shoot_3);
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