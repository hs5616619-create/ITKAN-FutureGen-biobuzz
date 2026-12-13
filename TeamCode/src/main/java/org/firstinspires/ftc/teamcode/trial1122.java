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

@Autonomous(name = "trial1122", group = "Autonomous")
public class trial1122 extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.7767, 9.0774, 90);
    private final Pose shoot1 = poseFactory.of(58.776, 8.9078, 90);
    private final Pose point2Start = poseFactory.of(58.776, 8.9078, 90);
    private final Pose point2 = poseFactory.of(24.0573, 10.4294, 180);
    private final Pose point2Control1 = poseFactory.of(29.1468, 28.5212, 0);
    private final Pose intake1Start = poseFactory.of(24.0573, 10.4294, 180);
    private final Pose intake1 = poseFactory.of(10.9635, 9.6468, 180);
    private final Pose shoot2Start = poseFactory.of(10.9635, 9.6468, 180);
    private final Pose shoot2 = poseFactory.of(58.8691, 20.57, 90);
    private final Pose intake2Start = poseFactory.of(58.8691, 20.57, 90);
    private final Pose intake2 = poseFactory.of(12.8048, 46.6252, 180);
    private final Pose point6Start = poseFactory.of(12.8048, 46.6252, 180);
    private final Pose point6 = poseFactory.of(22.8685, 46.1722, 270);
    private final Pose shoot3Start = poseFactory.of(22.8685, 46.1722, 270);
    private final Pose shoot3 = poseFactory.of(57.951, 117.6902, 270);
    private final Pose shoot3Control1 = poseFactory.of(39.4796, 137.743, 0);
    private final Pose intake3Start = poseFactory.of(57.951, 117.6902, 270);
    private final Pose intake3 = poseFactory.of(46.8011, 127.2506, 90);
    private final Pose shoot4Start = poseFactory.of(46.8011, 127.2506, 90);
    private final Pose shoot4 = poseFactory.of(57.326, 117.605, 270);
    private final Pose point10Start = poseFactory.of(57.326, 117.605, 270);
    private final Pose point10 = poseFactory.of(31.7401, 117.8071, 0);
    private final Pose point11 = poseFactory.of(29.7138, 61.6475, 0);
    private final Pose point12 = poseFactory.of(9.4524, 61.5149, 0);
    private final Pose point13 = poseFactory.of(9.6137, 87.3839, 0);

    private static final double TRANSFER_POWER = -1.0;   // pulls pollen in (same as HamzaTeli's L2)
    private static final double INTAKE_MS = 1500;        // TUNE: how long intakeFor() runs at a flower
    private static final double SHOOT_MS  = 1500;        // TUNE: how long shootFor() feeds the shooter

    private static final double TARGET_SHOOTER_VELOCITY = 1350; // encoder ticks per second
    private static final double VELOCITY_TOLERANCE = 100;         // same as HamzaTeli2
    private static final double STEADY_MS = 150;                  // same as HamzaTeli2
    private static final double SPINUP_TIMEOUT_MS = 1000;         // shoot anyway if never steady

    private static final double FLOWER_UP_POS   = 1.0;
    private static final double FLOWER_DOWN_POS = 0.6;   // TUNE with ServoTuner (HamzaTeli2 uses 0.6)
    private static final double FLOWER_MOVE_MS  = 750;   // time for the bar to get there


    // Same as HamzaTeli2 (swapped: 0.5 blocks, 0.0 lets pollen through). TUNE with ServoTuner.
    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS   = 0.0;

    private static final int SHOTS_TO_FIRE = 5;


    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo flowerServo1, flowerServo2;
    private Servo stopperServo;
    private final ElapsedTime steadyTimer = new ElapsedTime();

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                instant(() -> { setFlower(FLOWER_DOWN_POS); setTransfer(TRANSFER_POWER); }),
                follow(follower, shoot1()),
                waitMs(SPINUP_TIMEOUT_MS),
                shootFor(SHOOT_MS),
                follow(follower, path2()),
                follow(follower, intake1()),
                waitMs(1500),
                follow(follower, shoot2()),
                waitMs(SPINUP_TIMEOUT_MS),
                shootFor(SHOOT_MS),
                follow(follower, intake2()),
                waitMs(1500),
                follow(follower, path6()),
                follow(follower, shoot3()),
                waitMs(SPINUP_TIMEOUT_MS),
                shootFor(SHOOT_MS),
                follow(follower, intake3()),
                waitMs(1500),
                follow(follower, shoot4()),
                waitMs(SPINUP_TIMEOUT_MS),
                shootFor(SHOOT_MS),
                follow(follower, path10()),
                follow(follower, path11()),
                follow(follower, path12()),
                follow(follower, path13())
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
        follower.setPose(shoot1);
        follower.update();

        transferLeft = hardwareMap.get(DcMotor.class, "tl");
        transferRight = hardwareMap.get(DcMotor.class, "tr");
        shooterLeft = hardwareMap.get(DcMotorEx.class, "sl");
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

    public Path shoot1() {
        return Paths.line(start, shoot1).linear(start, shoot1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path intake1() {
        return Paths.line(intake1Start, intake1).linear(intake1Start, intake1);
    }

    public Path shoot2() {
        return Paths.line(shoot2Start, shoot2).linear(shoot2Start, shoot2);
    }

    public Path intake2() {
        return Paths.line(intake2Start, intake2).linear(intake2Start, intake2);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path shoot3() {
        return Paths.curve(shoot3Start, shoot3Control1, shoot3).linear(shoot3Start, shoot3);
    }

    public Path intake3() {
        return Paths.line(intake3Start, intake3).linear(intake3Start, intake3);
    }

    public Path shoot4() {
        return Paths.line(shoot4Start, shoot4).linear(shoot4Start, shoot4);
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10);
    }

    public Path path11() {
        return Paths.line(point10, point11).constant(point11);
    }

    public Path path12() {
        return Paths.line(point11, point12).constant(point12);
    }

    public Path path13() {
        return Paths.line(point12, point13).constant(point13);
    }
}
