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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Meet2BackAuton", group = "Autonomous")
public class Meet2BackAuton extends LinearOpMode {

    private static final double SHOOT_MS  = 1500;        // TUNE: how long shootFor() feeds the shooter
    private static final double TRANSFER_POWER = -1.0;
    private static final double TARGET_SHOOTER_VELOCITY = 1350; // encoder ticks per second
    private static final double SPINUP_TIMEOUT_MS = 2000;         // shoot anyway if never steady
    private static final double STOPPER_CLOSED_POS = 0.5;
    private static final double STOPPER_OPEN_POS   = 0.0;
    private static final double STEADY_MS = 150;
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(59.5938, 131.8276, 270);
    private final Pose startToShot = poseFactory.of(59.5249, 126.1525, 270);
    private static final double VELOCITY_TOLERANCE = 100;
    private final Pose shotToCornerStart = poseFactory.of(59.5249, 126.1525, 270);
    private final Pose shotToCorner = poseFactory.of(12.4292, 125.8244, 270);
    private final Pose cornerToParkStart = poseFactory.of(12.4292, 125.8244, 270);
    private final Pose cornerToPark = poseFactory.of(12.6221, 115.1992, 270);

//    private void setShooterVelocity(double ticksPerSecond) {
//        shooterLeft.setVelocity(ticksPerSecond);
//        shooterRight.setVelocity(ticksPerSecond);
//    }

    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo flowerServo1, flowerServo2;
    private Servo stopperServo;

    private final ElapsedTime steadyTimer = new ElapsedTime();

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, startToShot()),
//                shootFor(SHOOT_MS),
//                waitMs(2000),
                follow(follower, shotToCorner()),
                follow(follower, cornerToPark())
        );
    }



    Command shootFor(double ms) {
        return sequential(
//                instant(() -> setShooterVelocity(TARGET_SHOOTER_VELOCITY)),
                instant(() -> steadyTimer.reset()),
                race(waitUntil(() -> shooterReady()), waitMs(SPINUP_TIMEOUT_MS)),
                instant(() -> stopperServo.setPosition(STOPPER_OPEN_POS)),
                intakeFor(ms),
                instant(() -> stopperServo.setPosition(STOPPER_CLOSED_POS)),
                instant(() -> setShooterPower(0))
        );
    }
    private void setTransfer(double power) {
        transferLeft.setPower(power);
        transferRight.setPower(power);
    }
    private void setShooterPower(double power) {
        shooterLeft.setPower(power);
        shooterRight.setPower(power);
    }
    Command intakeFor(double ms) {
        return sequential(
                instant(() -> setTransfer(TRANSFER_POWER)),
                waitMs(ms),
                instant(() -> setTransfer(0))
        );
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
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        flowerServo1 = hardwareMap.get(Servo.class, "f1");
        flowerServo2 = hardwareMap.get(Servo.class, "f2");

        flowerServo1.setDirection(Servo.Direction.FORWARD);
        flowerServo2.setDirection(Servo.Direction.REVERSE);


        flowerServo1.setPosition(1.0);
        flowerServo2.setPosition(1.0);



        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            PoseHandoff.x=follower.pose().x();
            PoseHandoff.y=follower.pose().y();
            PoseHandoff.headingRad=follower.pose().heading();

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path startToShot() {
        return Paths.line(start, startToShot).linear(start, startToShot);
    }

    public Path shotToCorner() {
        return Paths.line(shotToCornerStart, shotToCorner).linear(shotToCornerStart, shotToCorner);
    }

    public Path cornerToPark() {
        return Paths.line(cornerToParkStart, cornerToPark).linear(cornerToParkStart, cornerToPark);
    }
}
