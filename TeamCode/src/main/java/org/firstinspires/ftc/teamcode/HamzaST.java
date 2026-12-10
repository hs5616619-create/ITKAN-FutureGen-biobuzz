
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

@Autonomous(name = "HamzaST", group = "Autonomous")
public class HamzaST extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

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
    // SHOOTER SETTINGS - COPIED FROM TELEOP V3c
    // ==========================================

    private static final double TARGET_VELOCITY = 1500.0;

    private static final double READY_BELOW = 30;
    private static final double READY_ABOVE = 50;

    private static final double STEADY_MS = 150;

    private static final double BACKOFF_MS = 150;
    private static final double BACKOFF_POWER = 0.3;

    private static final double FEED_MS = 70;
    private static final double TRANSFER_POWER = -0.8;

    private static final double MIN_CLOSED_MS = 1000;

    private static final double STAGE_POWER = -0.15;

    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS = 0.0;

    private static final double FLOWER_UP_POS = 1.0;

    private static final int SHOTS_TO_FIRE = 4;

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

    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime steadyTimer = new ElapsedTime();

    private enum ShootPhase {
        WAIT_READY,
        BACKOFF,
        FEED,
        RECOVER,
        DONE
    }

    private ShootPhase shootPhase = ShootPhase.WAIT_READY;

    private int shotsFired = 0;

    private double currentSpeed;

    // ==========================================
    // INITIALIZE SHOOTER
    // ==========================================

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

        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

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

    private void setShooterVelocity(double velocity) {
        shooterLeft.setVelocity(velocity);
        shooterRight.setVelocity(velocity);
    }

    private double shooterSpeed() {
        return (shooterLeft.getVelocity()
                + shooterRight.getVelocity()) / 2.0;
    }

    private void setTransfer(double power) {
        transferLeft.setPower(power);
        transferRight.setPower(power);
    }

    private boolean shooterReady() {

        currentSpeed = shooterSpeed();

        if (currentSpeed < TARGET_VELOCITY - READY_BELOW
                || currentSpeed > TARGET_VELOCITY + READY_ABOVE) {

            steadyTimer.reset();
        }

        return steadyTimer.milliseconds() >= STEADY_MS;
    }

    // ==========================================
    // AUTONOMOUS SHOOTING COMMAND
    // ==========================================

    private Command shootBalls() {

        return Command.build()

                .setStart(() -> {

                    shotsFired = 0;

                    shootPhase = ShootPhase.WAIT_READY;

                    phaseTimer.reset();
                    steadyTimer.reset();

                    stopperServo.setPosition(STOPPER_CLOSED_POS);

                    setTransfer(STAGE_POWER);

                    setShooterVelocity(TARGET_VELOCITY);
                })

                .setExecute(() -> {

                    // Keep shooter running at target speed.
                    setShooterVelocity(TARGET_VELOCITY);

                    switch (shootPhase) {

                        // WAIT FOR SHOOTER TO BECOME READY
                        case WAIT_READY:

                            stopperServo.setPosition(STOPPER_CLOSED_POS);
                            setTransfer(STAGE_POWER);

                            if (shooterReady()) {

                                shootPhase = ShootPhase.BACKOFF;

                                phaseTimer.reset();
                                steadyTimer.reset();

                            }

                            break;

                        // OPEN STOPPER AND BACK OFF
                        case BACKOFF:

                            stopperServo.setPosition(STOPPER_OPEN_POS);

                            setTransfer(BACKOFF_POWER);

                            steadyTimer.reset();

                            if (phaseTimer.milliseconds() >= BACKOFF_MS) {

                                shootPhase = ShootPhase.FEED;

                                phaseTimer.reset();

                            }

                            break;

                        // FEED ONE BALL
                        case FEED:

                            stopperServo.setPosition(STOPPER_OPEN_POS);

                            setTransfer(TRANSFER_POWER);

                            steadyTimer.reset();

                            if (phaseTimer.milliseconds() >= FEED_MS) {

                                shotsFired++;

                                shootPhase = ShootPhase.RECOVER;

                                phaseTimer.reset();
                                steadyTimer.reset();

                            }

                            break;

                        // CLOSE STOPPER AND LET SHOOTER RECOVER
                        case RECOVER:

                            stopperServo.setPosition(STOPPER_CLOSED_POS);

                            setTransfer(STAGE_POWER);

                            boolean ready = shooterReady();

                            if (phaseTimer.milliseconds() >= MIN_CLOSED_MS
                                    && ready) {

                                if (shotsFired >= SHOTS_TO_FIRE) {

                                    shootPhase = ShootPhase.DONE;

                                } else {

                                    shootPhase = ShootPhase.BACKOFF;

                                    phaseTimer.reset();
                                    steadyTimer.reset();

                                }
                            }

                            break;

                        // FINISHED
                        case DONE:

                            stopperServo.setPosition(STOPPER_CLOSED_POS);

                            setTransfer(0);

                            setShooterVelocity(0);

                            break;
                    }

                })

                .setDone(() -> shootPhase == ShootPhase.DONE)

                .setEnd(endCondition -> {

                    stopperServo.setPosition(STOPPER_CLOSED_POS);

                    setTransfer(0);

                    setShooterVelocity(0);

                });
    }

    // ==========================================
    // AUTONOMOUS ROUTINE
    // ==========================================

    public Command autoRoutine() {

        return sequential(

                follow(follower, path1()),

                follow(follower, shoot()),

                // SHOOT FOUR BALLS BEFORE CONTINUING
                shootBalls(),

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

        telemetry.addLine("HamzaST Ready");
        telemetry.addLine("Shooter Initialized");
        telemetry.update();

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

            telemetry.addData("Shooting Phase", shootPhase);
            telemetry.addData("Shots Fired", shotsFired);
            telemetry.addData("Shooter Speed", shooterSpeed());
            telemetry.addData("Target Speed", TARGET_VELOCITY);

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
    }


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
