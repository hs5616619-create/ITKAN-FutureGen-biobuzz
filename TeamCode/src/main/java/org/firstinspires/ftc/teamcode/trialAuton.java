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

@Autonomous(name = "trialAuton", group = "Autonomous")
public class trialAuton extends LinearOpMode {

    private static final double TRANSFER_POWER = -1.0;   // pulls pollen in (same as HamzaTeli's L2)
    private static final double INTAKE_MS = 1500;        // TUNE: how long intakeFor() runs at a flower
    private static final double SHOOT_MS  = 1500;        // TUNE: how long shootFor() feeds the shooter

    private static final double TARGET_SHOOTER_VELOCITY = 1350; // encoder ticks per second
    private static final double VELOCITY_TOLERANCE = 100;         // same as HamzaTeli2
    private static final double STEADY_MS = 150;                  // same as HamzaTeli2
    private static final double SPINUP_TIMEOUT_MS = 2000;         // shoot anyway if never steady

    private static final double FLOWER_UP_POS   = 1.0;
    private static final double FLOWER_DOWN_POS = 0.6;   // TUNE with ServoTuner (HamzaTeli2 uses 0.6)
    private static final double FLOWER_MOVE_MS  = 750;   // time for the bar to get there
    private static final double BACKUP_INCHES   = 6;     // TUNE: how far to back out of a flower after intaking

    // Same as HamzaTeli2 (swapped: 0.5 blocks, 0.0 lets pollen through). TUNE with ServoTuner.
    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS   = 0.0;

    private static final int SHOTS_TO_FIRE = 5;


    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo flowerServo1, flowerServo2;
    private Servo stopperServo;
    private final ElapsedTime steadyTimer = new ElapsedTime();


    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.8048, 8.4555, 90);
    private final Pose startToShotOne = poseFactory.of(59.7788, 17.9536, 90);
    private final Pose underHive = poseFactory.of(59.0048, 123.3378, 90.4208);
    private final Pose flowerDownStart = poseFactory.of(59.0048, 123.3378, 90);
    private final Pose flowerDown = poseFactory.of(46.7404, 123.2067, 90);
    private final Pose intake = poseFactory.of(46.7978, 131.4937, 89.6034);
    private final Pose flowerUp = poseFactory.of(46.7047, 123.2034, 89.3569);
    private final Pose shotTwoStart = poseFactory.of(46.7047, 123.2034, 90);
    private final Pose shotTwo = poseFactory.of(58.8578, 123.1136, 270);
    private final Pose flowerDown_2Start = poseFactory.of(58.8578, 123.1136, 270);
    private final Pose flowerDown_2 = poseFactory.of(17.5217, 47.33, 180);
    private final Pose flowerDown_2Control1 = poseFactory.of(35.2167, 127.0405, 0);
    private final Pose intake_2Start = poseFactory.of(17.5217, 47.33, 180);
    private final Pose intake_2 = poseFactory.of(10.5664, 47.1744, 180);
    private final Pose flowerUp_2Start = poseFactory.of(10.5664, 47.1744, 180);
    private final Pose flowerUp_2 = poseFactory.of(17.168, 47.1778, 180);
    private final Pose shotThreeStart = poseFactory.of(17.168, 47.1778, 180);
    private final Pose shotThree = poseFactory.of(59.2235, 123.1948, 270);
    private final Pose shotThreeControl1 = poseFactory.of(35.3032, 127.0541, 0);
    private final Pose parkOneStart = poseFactory.of(59.2235, 123.1948, 270);
    private final Pose parkOne = poseFactory.of(22.946, 70.4859, 270);
    private final Pose parkOneControl1 = poseFactory.of(38.6854, 126.7925, 0);
    private final Pose parkTwoStart = poseFactory.of(22.946, 70.4859, 270);
    private final Pose parkTwo = poseFactory.of(13.6831, 70.2825, 270);
    private final Pose parkThreeStart = poseFactory.of(13.6831, 70.2825, 270);
    private final Pose parkThree = poseFactory.of(13.2829, 96.4534, 270);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, startToShotOne()),
                shootFor(SHOOT_MS),
                follow(follower, underHive()),
                follow(follower, flowerDown()),
                lowerFlower(),
                follow(follower, intake()),
                intakeFor(INTAKE_MS),
                follow(follower, flowerUp()),
                liftFlower(),
                follow(follower, shotTwo()),
                shootFor(SHOOT_MS),
                follow(follower, flowerDown_2()),
                lowerFlower(),
                follow(follower, intake_2()),
                intakeFor(INTAKE_MS),
                follow(follower, flowerUp_2()),
                liftFlower(),
                follow(follower, shotThree()),
                shootFor(SHOOT_MS),
                follow(follower, parkOne()),
                follow(follower, parkTwo()),
                follow(follower, parkThree())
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

    Command shootFor(double ms) {
        return sequential(
                instant(() -> setShooterVelocity(TARGET_SHOOTER_VELOCITY)),
                instant(() -> steadyTimer.reset()),
                race(waitUntil(() -> shooterReady()), waitMs(SPINUP_TIMEOUT_MS)),
                instant(() -> stopperServo.setPosition(STOPPER_OPEN_POS)),
                intakeFor(ms),
                instant(() -> stopperServo.setPosition(STOPPER_CLOSED_POS)),
                instant(() -> setShooterPower(0))
        );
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

    // True only once the speed has stayed close to the target for STEADY_MS.
    private boolean shooterReady() {
        double error = Math.abs(shooterSpeed() - TARGET_SHOOTER_VELOCITY);
        if (error > VELOCITY_TOLERANCE) {
            steadyTimer.reset();
        }
        return steadyTimer.milliseconds() >= STEADY_MS;
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);   // sets up the 4 drive motors and the Pinpoint
        follower.setPose(startToShotOne);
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

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("shooter speed", shooterSpeed());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        setTransfer(0);
        setShooterPower(0);
    }

    public Path startToShotOne() {
        return Paths.line(start, startToShotOne).linear(start, startToShotOne);
    }

    public Path underHive() {
        return Paths.line(startToShotOne, underHive).tangent();
    }

    public Path flowerDown() {
        return Paths.line(flowerDownStart, flowerDown).linear(flowerDownStart, flowerDown);
    }

    public Path intake() {
        return Paths.line(flowerDown, intake).tangent();
    }

    public Path flowerUp() {
        return Paths.line(intake, flowerUp).reverseTangent();
    }

    public Path shotTwo() {
        return Paths.line(shotTwoStart, shotTwo).linear(shotTwoStart, shotTwo);
    }

    public Path flowerDown_2() {
        return Paths.curve(flowerDown_2Start, flowerDown_2Control1, flowerDown_2).linear(flowerDown_2Start, flowerDown_2);
    }

    public Path intake_2() {
        return Paths.line(intake_2Start, intake_2).linear(intake_2Start, intake_2);
    }

    public Path flowerUp_2() {
        return Paths.line(flowerUp_2Start, flowerUp_2).linear(flowerUp_2Start, flowerUp_2);
    }

    public Path shotThree() {
        return Paths.curve(shotThreeStart, shotThreeControl1, shotThree).linear(shotThreeStart, shotThree);
    }

    public Path parkOne() {
        return Paths.curve(parkOneStart, parkOneControl1, parkOne).linear(parkOneStart, parkOne);
    }

    public Path parkTwo() {
        return Paths.line(parkTwoStart, parkTwo).linear(parkTwoStart, parkTwo);
    }

    public Path parkThree() {
        return Paths.line(parkThreeStart, parkThree).linear(parkThreeStart, parkThree);
    }
}

