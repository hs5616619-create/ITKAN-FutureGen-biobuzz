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

@Autonomous(name = "HamzaSS", group = "Autonomous")
public class HamzaSS extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ==========================================
    // ORIGINAL POSES - UNCHANGED
    // ==========================================

    private final Pose start = poseFactory.of(57.9274, 8.1959, 90);
    private final Pose firstShoot = poseFactory.of(58.0589, 24.3693, 90);

    private final Pose flowerDownStart = poseFactory.of(58.0589, 24.3693, 90);
    private final Pose flowerDown = poseFactory.of(22.0999, 46.2303, 180);
    private final Pose flowerDownControl1 = poseFactory.of(34.6004, 12.7674, 0);

    private final Pose intakeStart = poseFactory.of(22.0999, 46.2303, 180);
    private final Pose intake = poseFactory.of(11.5329, 46.3771, 180);

    private final Pose flowerUpStart = poseFactory.of(11.5329, 46.3771, 180);
    private final Pose flowerUp = poseFactory.of(22.0526, 46.2691, 180);

    private final Pose secondShootStart = poseFactory.of(22.0526, 46.2691, 180);
    private final Pose secondShoot = poseFactory.of(57.8712, 20.7437, 90);
    private final Pose secondShootControl1 = poseFactory.of(34.6399, 12.8593, 0);

    private final Pose point6Start = poseFactory.of(57.8712, 20.7437, 90);
    private final Pose point6 = poseFactory.of(21.9565, 46.1016, 180);
    private final Pose point6Control1 = poseFactory.of(34.3233, 12.6621, 0);

    private final Pose point7Start = poseFactory.of(21.9565, 46.1016, 180);
    private final Pose point7 = poseFactory.of(15.8191, 85.873, 180);

    private final Pose point8Start = poseFactory.of(15.8191, 85.873, 180);
    private final Pose point8 = poseFactory.of(15.6404, 100.6733, 180);

    // ==========================================
    // SHOOTER SETTINGS - FROM TELEOP V3c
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

    // Change these to match the number of balls available
    private static final int FIRST_SHOTS = 4;
    private static final int SECOND_SHOTS = 4;

    // ==========================================
    // FLOWER SETTINGS - FROM TELEOP V3c
    // ==========================================

    private static final double FLOWER_UP_POS = 1.0;
    private static final double FLOWER_DOWN_POS = 0.6;

    // ==========================================
    // STOPPER SETTINGS - FROM TELEOP V3c
    // ==========================================

    private static final double STOPPER_CLOSED_POS = 0.7;
    private static final double STOPPER_OPEN_POS = 0.0;

    // ==========================================
    // HARDWARE
    // ==========================================

    private DcMotorEx shooterLeft;
    private DcMotorEx shooterRight;

    private DcMotor transferLeft;
    private DcMotor transferRight;

    private Servo flowerServo1;
    private Servo flowerServo2;
    private Servo stopperServo;

    // ==========================================
    // SHOOTING STATE
    // ==========================================

    private enum ShootPhase {
        WAIT_READY,
        BACKOFF,
        FEED,
        RECOVER,
        DONE
    }

    private int shotsFired = 0;
    private ShootPhase shootPhase = ShootPhase.DONE;

    // ==========================================
    // INITIALIZE HARDWARE
    // ==========================================

    private void initializeHardware() {

        shooterLeft = hardwareMap.get(DcMotorEx.class, "sl");
        shooterRight = hardwareMap.get(DcMotorEx.class, "sr");

        transferLeft = hardwareMap.get(DcMotor.class, "tl");
        transferRight = hardwareMap.get(DcMotor.class, "tr");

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

        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transferLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        setFlower(FLOWER_UP_POS);

        stopperServo.setPosition(STOPPER_CLOSED_POS);

        setTransfer(0);
    }

    // ==========================================
    // MECHANISM METHODS
    // ==========================================

    private void setFlower(double position) {
        flowerServo1.setPosition(position);
        flowerServo2.setPosition(position);
    }

    private void setTransfer(double power) {
        transferLeft.setPower(power);
        transferRight.setPower(power);
    }

    private void setShooterVelocity(double velocity) {
        shooterLeft.setVelocity(velocity);
        shooterRight.setVelocity(velocity);
    }

    private double shooterSpeed() {
        return (shooterLeft.getVelocity()
                + shooterRight.getVelocity()) / 2.0;
    }

    private boolean shooterReady(ElapsedTime steadyTimer) {

        double speed = shooterSpeed();

        if (speed < TARGET_VELOCITY - READY_BELOW
                || speed > TARGET_VELOCITY + READY_ABOVE) {

            steadyTimer.reset();
        }

        return steadyTimer.milliseconds() >= STEADY_MS;
    }

    // ==========================================
    // SHOOTING COMMAND
    // ==========================================

    private Command shootBalls(int numberOfShots) {

        final int[] fired = {0};
        final ShootPhase[] phase = {ShootPhase.WAIT_READY};

        final ElapsedTime phaseTimer = new ElapsedTime();
        final ElapsedTime steadyTimer = new ElapsedTime();

        return Command.build()

                .setStart(() -> {

                    fired[0] = 0;
                    phase[0] = ShootPhase.WAIT_READY;

                    phaseTimer.reset();
                    steadyTimer.reset();

                    stopperServo.setPosition(STOPPER_CLOSED_POS);

                    setTransfer(STAGE_POWER);
                    setShooterVelocity(TARGET_VELOCITY);

                })

                .setExecute(() -> {

                    setShooterVelocity(TARGET_VELOCITY);

                    switch (phase[0]) {

                        case WAIT_READY:

                            stopperServo.setPosition(STOPPER_CLOSED_POS);
                            setTransfer(STAGE_POWER);

                            if (shooterReady(steadyTimer)) {

                                phase[0] = ShootPhase.BACKOFF;

                                phaseTimer.reset();
                                steadyTimer.reset();
                            }

                            break;

                        case BACKOFF:

                            stopperServo.setPosition(STOPPER_OPEN_POS);
                            setTransfer(BACKOFF_POWER);

                            steadyTimer.reset();

                            if (phaseTimer.milliseconds() >= BACKOFF_MS) {

                                phase[0] = ShootPhase.FEED;
                                phaseTimer.reset();
                            }

                            break;

                        case FEED:

                            stopperServo.setPosition(STOPPER_OPEN_POS);
                            setTransfer(TRANSFER_POWER);

                            steadyTimer.reset();

                            if (phaseTimer.milliseconds() >= FEED_MS) {

                                fired[0]++;

                                phase[0] = ShootPhase.RECOVER;

                                phaseTimer.reset();
                                steadyTimer.reset();
                            }

                            break;

                        case RECOVER:

                            stopperServo.setPosition(STOPPER_CLOSED_POS);
                            setTransfer(STAGE_POWER);

                            boolean ready = shooterReady(steadyTimer);

                            if (phaseTimer.milliseconds() >= MIN_CLOSED_MS
                                    && ready) {

                                if (fired[0] >= numberOfShots) {

                                    phase[0] = ShootPhase.DONE;

                                } else {

                                    phase[0] = ShootPhase.BACKOFF;

                                    phaseTimer.reset();
                                    steadyTimer.reset();
                                }
                            }

                            break;

                        case DONE:

                            stopperServo.setPosition(STOPPER_CLOSED_POS);
                            setTransfer(0);
                            setShooterVelocity(0);

                            break;
                    }
                })

                .setDone(() -> phase[0] == ShootPhase.DONE)

                .setEnd(endCondition -> {

                    stopperServo.setPosition(STOPPER_CLOSED_POS);

                    setTransfer(0);
                    setShooterVelocity(0);

                    shotsFired = fired[0];
                    shootPhase = phase[0];

                });
    }

    // ==========================================
    // INTAKE COMMAND
    // ==========================================

    private Command startIntake() {

        return instant(() -> setTransfer(TRANSFER_POWER));
    }

    private Command stopIntake() {

        return instant(() -> setTransfer(0));
    }

    // ==========================================
    // FLOWER COMMANDS
    // ==========================================

    private Command flowerDownCommand() {

        return instant(() -> setFlower(FLOWER_DOWN_POS));
    }

    private Command flowerUpCommand() {

        return instant(() -> setFlower(FLOWER_UP_POS));
    }

    // ==========================================
    // AUTONOMOUS ROUTINE
    // ==========================================

    public Command autoRoutine() {

        return sequential(

                // FIRST SHOOTING POSITION
                follow(follower, firstShoot()),

                shootBalls(FIRST_SHOTS),

                // MOVE TO FLOWER AND LOWER IT
                follow(follower, flowerDown()),

                flowerDownCommand(),

                // INTAKE WHILE MOVING TO INTAKE POSITION
                startIntake(),

                follow(follower, intake()),

                stopIntake(),

                // RETURN AND RAISE FLOWER
                follow(follower, flowerUp()),

                flowerUpCommand(),

                // SECOND SHOOTING POSITION
                follow(follower, secondShoot()),

                shootBalls(SECOND_SHOTS),

                // REMAINING ORIGINAL PATHS
                follow(follower, path6()),

                follow(follower, path7()),

                follow(follower, path8())

        );
    }

    // ==========================================
    // RUN AUTONOMOUS
    // ==========================================

    @Override
    public void runOpMode() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        initializeHardware();

        follower.setPose(start);

        follower.update();
        PoseHandoff.save(follower.pose());

        telemetry.addLine("AutoPath Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        schedule(autoRoutine());

        while (opModeIsActive()) {

            follower.update();

            Scheduler.execute();
            PoseHandoff.save(follower.pose());

            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Heading", follower.pose().heading());

            telemetry.addData("Shooter Speed", shooterSpeed());

            telemetry.addData("Shots Fired", shotsFired);

            telemetry.addData("Shooting Phase", shootPhase);

            if (follower.currentPath() != null) {

                telemetry.addData(
                        "Distance Remaining",
                        follower.distanceToEndpoint()
                );

                telemetry.addData(
                        "Path Number",
                        follower.pathIndex()
                );
            }

            telemetry.update();
        }

        setTransfer(0);

        stopperServo.setPosition(STOPPER_CLOSED_POS);

        setFlower(FLOWER_UP_POS);

        setShooterVelocity(0);
        PoseHandoff.save(follower.pose());
    }

    // ==========================================
    // ORIGINAL PATH METHODS
    // ==========================================

    public Path firstShoot() {

        return Paths.line(start, firstShoot)
                .linear(start, firstShoot);
    }

    public Path flowerDown() {

        return Paths.curve(
                flowerDownStart,
                flowerDownControl1,
                flowerDown
        ).linear(flowerDownStart, flowerDown);
    }

    public Path intake() {

        return Paths.line(intakeStart, intake)
                .linear(intakeStart, intake);
    }

    public Path flowerUp() {

        return Paths.line(flowerUpStart, flowerUp)
                .linear(flowerUpStart, flowerUp);
    }

    public Path secondShoot() {

        return Paths.curve(
                secondShootStart,
                secondShootControl1,
                secondShoot
        ).linear(secondShootStart, secondShoot);
    }

    public Path path6() {

        return Paths.curve(
                point6Start,
                point6Control1,
                point6
        ).linear(point6Start, point6);
    }

    public Path path7() {

        return Paths.line(point7Start, point7)
                .linear(point7Start, point7);
    }

    public Path path8() {

        return Paths.line(point8Start, point8)
                .linear(point8Start, point8);
    }
}
