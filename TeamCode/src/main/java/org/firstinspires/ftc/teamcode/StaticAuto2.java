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

// StaticAuto2 = AutoPath route + one-ball-at-a-time shooting (after shoot1 and shoot2 only).
// Transfer runs the whole auto. Flower bar goes up at INIT and stays up.
@Autonomous(name = "Static Auto 2", group = "Autonomous")
public class StaticAuto2 extends LinearOpMode {

    private static final double TRANSFER_POWER = -1.0;   // pulls pollen in. Runs the whole auto.
    private static final double INTAKE_PAUSE_MS = 1500;  // TUNE: how long to sit at the intake spot

    private double target = 1500;   // encoder ticks per second. TUNE during INIT: D-pad UP/DOWN +/-25
    private static final double STEADY_MS = 150;
    // Pedro says a path is done when it's CLOSE, but the robot can still be turning a few degrees.
    // Wait this long at each shooting spot before shooting. TUNE: 0 = no wait.
    private static final double SETTLE_MS = 300;

    private static final double FLOWER_UP_POS = 1.0;     // goes up at INIT, never comes down

    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS   = 0.0;

    // ---- ONE BALL AT A TIME (same as FrontSingleShootingChanges) ----
    private static final double READY_BELOW     = 30;    // fire only at >= target - 30
    private static final double READY_ABOVE     = 50;    //       and <= target + 50
    private static final double BALL_TIMEOUT_MS = 1500;  // fire anyway if it never gets steady
    private static final double BACKOFF_MS      = 150;   // stopper open, back the ball off it so it can swing
    private static final double BACKOFF_POWER   = 0.3;   // opposite of TRANSFER_POWER
    private double feedMs = 100;       // TUNE during INIT: D-pad L/R +/-10
    private static final double COOLDOWN_MS     = 500;   // stopper closed; the speed dip shows up ~0.4 s after a shot
    private double stagePower = -0.3;  // gentle push of the next ball to the closed stopper. TUNE during INIT: SQUARE cycles

    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo flowerServo1, flowerServo2;
    private Servo stopperServo;
    private final ElapsedTime steadyTimer = new ElapsedTime();

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.7589, 7.9548, 90);
    private final Pose shoot1 = poseFactory.of(58.6856, 15.8838, 90);
    private final Pose point2Start = poseFactory.of(58.6856, 15.8838, 90);
    private final Pose point2 = poseFactory.of(28.1514, 9.5303, 180);
    private final Pose point2Control1 = poseFactory.of(26.6562, 35.9632, 0);
    private final Pose intakepuase = poseFactory.of(10.0643, 9.7584, 180);
    private final Pose point4 = poseFactory.of(27.5955, 9.5866, 180);
    private final Pose shoot2Start = poseFactory.of(27.5955, 9.5866, 180);
    private final Pose shoot2 = poseFactory.of(58.271, 15.8846, 90);
    private final Pose shoot2Control1 = poseFactory.of(26.2743, 36.2067, 0);
    private final Pose point6 = poseFactory.of(17.0224, 48.2348, 90);
    private final Pose point7Start = poseFactory.of(17.0224, 48.2348, 90);
    private final Pose point7 = poseFactory.of(12.4581, 99.9989, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, shoot1()),
                waitMs(SETTLE_MS),
                shootBalls(),
                follow(follower, path2()),
                follow(follower, intakepuase()),
                waitMs(INTAKE_PAUSE_MS),   // pause for intake (transfer is already running)
                follow(follower, path4()),
                follow(follower, shoot2()),
                waitMs(SETTLE_MS),
                shootBalls(),
                follow(follower, path6()),
                follow(follower, path7())
        );
    }

    Command shootBalls() {
        return sequential(
                instant(() -> setShooterVelocity(target)),
                shootOne(),
                shootOne(),
                shootOne(),
                instant(() -> setTransfer(TRANSFER_POWER)),   // back to always running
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
        follower = Constants.create(hardwareMap);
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
        setFlower(FLOWER_UP_POS);   // flower bar up on INIT, never lowered

        // INIT tuning: set these before pressing START.
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false, lastSquare = false;
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.dpad_up && !lastUp)       target += 25;
            if (gamepad1.dpad_down && !lastDown)   target -= 25;
            if (gamepad1.dpad_right && !lastRight) feedMs += 10;
            if (gamepad1.dpad_left && !lastLeft)   feedMs = Math.max(20, feedMs - 10);
            if (gamepad1.square && !lastSquare)    stagePower = stagePower <= -0.29 ? 0 : Math.round((stagePower - 0.1) * 10) / 10.0;
            lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down; lastLeft = gamepad1.dpad_left;
            lastRight = gamepad1.dpad_right; lastSquare = gamepad1.square;
            telemetry.addLine("Ready. Press START.");
            telemetry.addData("Flywheel target (D-pad U/D)", "%.0f", target);
            telemetry.addData("FEED_MS (D-pad L/R)", "%.0f", feedMs);
            telemetry.addData("STAGE_POWER (SQUARE)", "%.2f", stagePower);
            telemetry.update();
        }
        waitForStart();

        setTransfer(TRANSFER_POWER);   // transfer runs for the whole auto
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("shooter speed", shooterSpeed());

            PoseHandoff.save(follower.pose());   // so teleop can pick up the pose

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        setTransfer(0);
        setShooterPower(0);
    }

    public Path shoot1() {
        return Paths.line(start, shoot1).linear(start, shoot1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path intakepuase() {
        return Paths.line(point2, intakepuase).constant(intakepuase);
    }

    public Path path4() {
        return Paths.line(intakepuase, point4).constant(point4);
    }

    public Path shoot2() {
        return Paths.curve(shoot2Start, shoot2Control1, shoot2).linear(shoot2Start, shoot2);
    }

    public Path path6() {
        return Paths.line(shoot2, point6).constant(point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }
}