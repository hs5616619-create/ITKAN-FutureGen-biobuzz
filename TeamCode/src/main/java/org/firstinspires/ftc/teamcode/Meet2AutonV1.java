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
 * Meet2AutonV1 (was Meet2Auton). FrontFull (was Meet2AutonV2) = this + a 300 ms pause before each shot.
 *
 * TUNING THE FLOWER STOPS (robot getting stuck pushing into a flower)
 * Pedro only finishes a path when the robot reaches its end point. If that point is deeper than the
 * flower lets the robot go, it pushes until FLOWER_DRIVE_TIMEOUT_MS (1.5 s) runs out.
 * Instead of guessing numbers, drive the robot there by hand and read the pose off telemetry:
 *   1. Place the robot at the start spot. Run THIS auton, press STOP once it's in front of the flower
 *      (at flowerDown1 / flowerDown2, after the bar lowers).
 *   2. INIT a teleop that takes the pose handoff (Meet2TeleopV2 / V3 / V3a / V3b). INIT it only ONCE:
 *      the top telemetry line must say "GOT AUTON POSE", not "NO AUTON POSE".
 *   3. Drive into the flower by hand: CENTERED on it, and only as deep as it goes WITHOUT pushing.
 *      Read "x, y" and "heading (deg)" from telemetry.
 *   4. Compare with where the auton stops and change the FLOWER TUNING numbers (FLOWER1_CENTER / _DEPTH,
 *      FLOWER2_CENTER / _DEPTH) by the difference:
 *        flower 1: depth = x (smaller x = deeper), center = y
 *        flower 2: depth = y (bigger y = deeper),  center = x
 *   5. Re-run the auton. If it reaches the stop in well under 1.5 s it isn't pushing anymore;
 *      then lower FLOWER_DRIVE_TIMEOUT_MS (~800) so a bad run wastes less time.
 * The numbers only fit this file's start pose: setPose(startToShoot1Pose) below. Change that and re-tune.
 */
@Autonomous(name = "Meet2AutonV1", group = "Autonomous")
public class Meet2AutonV1 extends LinearOpMode {

    private static final double TRANSFER_POWER = -1.0;   // pulls pollen in (same as HamzaTeli's L2)
    private static final double INTAKE_MS = 1500;        // TUNE: how long intakeFor() runs at a flower
    private static final double SHOOT_MS  = 1500;        // TUNE: how long shootFor() feeds the shooter

    private static final double TARGET_SHOOTER_VELOCITY = 1600; // encoder ticks per second
    private static final double VELOCITY_TOLERANCE = 100;         // same as HamzaTeli2
    private static final double STEADY_MS = 150;                  // same as HamzaTeli2
    private static final double SPINUP_TIMEOUT_MS = 2000;         // shoot anyway if never steady

    private static final double FLOWER_UP_POS   = 1.0;
    private static final double FLOWER_DOWN_POS = 0.6;   // TUNE with ServoTuner (HamzaTeli2 uses 0.6)
    private static final double FLOWER_MOVE_MS  = 750;   // time for the bar to get there
    private static final double BACKUP_INCHES   = 6;     // TUNE: how far to back out of a flower after intaking
    // ===== FLOWER TUNING (inches). 0 = the original path. =====
    // CENTER = slide the robot sideways along the flower; moves every point of that flower's visit together.
    // DEPTH  = how far into the flower it drives. + = deeper, - = shallower. Moves only the stop point
    //          (and the start of the back-out path, which begins there).
    // FLOWER 1 (robot faces -x): CENTER moves along y, + = up the field (+y). Was raised 2 in because it stopped too low.
    private static final double FLOWER1_CENTER = 2;
    private static final double FLOWER1_DEPTH  = 0;
    // FLOWER 2 (robot faces +y): CENTER moves along x, + = right (+x).
    private static final double FLOWER2_CENTER = 0;
    private static final double FLOWER2_DEPTH  = 0;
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

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose sTART = poseFactory.of(59.9788, 9, 0);
    private final Pose startToShoot1Pose = poseFactory.of(59.7203, 13.9835, 90);
    private final Pose shoot1PoseToFlowerDown1PoseStart = poseFactory.of(59.7203, 13.9835, 90);
    private final Pose shoot1PoseToFlowerDown1Pose = poseFactory.of(21.8519, 46.8937 + FLOWER1_CENTER, 180);
    private final Pose flowerDown1PoseToFlower1Start = poseFactory.of(21.8519, 46.8937 + FLOWER1_CENTER, 180);
    private final Pose flowerDown1PoseToFlower1 = poseFactory.of(9.8523 - FLOWER1_DEPTH, 46.7747 + FLOWER1_CENTER, 180);   // flower 1 stop
    private final Pose flower1ToFlowerDown1PoseStart = poseFactory.of(9.8523 - FLOWER1_DEPTH, 46.7747 + FLOWER1_CENTER, 180);
    private final Pose flower1ToFlowerDown1Pose = poseFactory.of(17.0972, 46.6254 + FLOWER1_CENTER, 180);
    private final Pose flowerDown1PoseToShoot2PoseStart = poseFactory.of(17.0972, 46.6254 + FLOWER1_CENTER, 180);
    private final Pose flowerDown1PoseToShoot2Pose = poseFactory.of(63.621, 126.3525, 263);
    private final Pose flowerDown1PoseToShoot2PoseControl1 = poseFactory.of(14.4827, 107.2396, 0);
    private final Pose shoot2PoseToFlowerDown2PoseStart = poseFactory.of(63.621, 126.3525, 263);
    private final Pose shoot2PoseToFlowerDown2Pose = poseFactory.of(46.6685 + FLOWER2_CENTER, 118.7013, 90);
    private final Pose flowerDown2PoseToFlower2Start = poseFactory.of(46.6685 + FLOWER2_CENTER, 118.7013, 90);
    private final Pose flowerDown2PoseToFlower2 = poseFactory.of(46.7152 + FLOWER2_CENTER, 131.3486 + FLOWER2_DEPTH, 90);
    private final Pose flower2PoseToFlowerDown2PoseStart = poseFactory.of(46.7152 + FLOWER2_CENTER, 131.3486 + FLOWER2_DEPTH, 90);
    private final Pose flower2PoseToFlowerDown2Pose = poseFactory.of(46.7343 + FLOWER2_CENTER, 124.712, 90);
    private final Pose flowerDown2PoseToShoot2PoseStart = poseFactory.of(46.7343 + FLOWER2_CENTER, 124.712, 90);
    private final Pose flowerDown2PoseToShoot2Pose = poseFactory.of(64.276, 122.7908, 263);
    private final Pose shoot2PoseToPrepForParkPoseStart = poseFactory.of(64.276, 122.7908, 263);
    private final Pose shoot2PoseToPrepForParkPose = poseFactory.of(14.7567, 79.9862, 90);
    private final Pose prepForParkPoseToLandingZoneStart = poseFactory.of(14.7567, 79.9862, 90);
    private final Pose prepForParkPoseToLandingZone = poseFactory.of(14.3685, 95.6326, 90);

    // Follow a path, but give up after ms and go on to the next step (so it can't get stuck on a flower).
    Command followFor(Path path, double ms) {
        return race(follow(follower, path), waitMs(ms));
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, startToShoot1Pose()),
                shootFor(SHOOT_MS),
                follow(follower, shoot1PoseToFlowerDown1Pose()),
                lowerFlower(),
                followFor(flowerDown1PoseToFlower1(), FLOWER_DRIVE_TIMEOUT_MS),
                intakeFor(INTAKE_MS),
                followFor(flower1ToFlowerDown1Pose(), FLOWER_DRIVE_TIMEOUT_MS),
                liftFlower(),
                follow(follower, flowerDown1PoseToShoot2Pose()),
                shootFor(SHOOT_MS),
                follow(follower, shoot2PoseToFlowerDown2Pose()),
                lowerFlower(),
                followFor(flowerDown2PoseToFlower2(), FLOWER_DRIVE_TIMEOUT_MS),
                intakeFor(INTAKE_MS),
                followFor(flower2PoseToFlowerDown2Pose(), FLOWER_DRIVE_TIMEOUT_MS),
                liftFlower(),
                follow(follower, flowerDown2PoseToShoot2Pose()),
                shootFor(SHOOT_MS),
                follow(follower, shoot2PoseToPrepForParkPose()),
                follow(follower, prepForParkPoseToLandingZone())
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
        follower.setPose(startToShoot1Pose);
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

            // save the pose every loop so teleop can pick it up (PoseHandoff)
            PoseHandoff.save(follower.pose());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        setTransfer(0);
        setShooterPower(0);
    }

    public Path startToShoot1Pose() {
        return Paths.line(sTART, startToShoot1Pose).constant(startToShoot1Pose);
    }

    public Path shoot1PoseToFlowerDown1Pose() {
        return Paths.line(shoot1PoseToFlowerDown1PoseStart, shoot1PoseToFlowerDown1Pose).linear(shoot1PoseToFlowerDown1PoseStart, shoot1PoseToFlowerDown1Pose);
    }

    public Path flowerDown1PoseToFlower1() {
        return Paths.line(flowerDown1PoseToFlower1Start, flowerDown1PoseToFlower1).linear(flowerDown1PoseToFlower1Start, flowerDown1PoseToFlower1);
    }

    public Path flower1ToFlowerDown1Pose() {
        return Paths.line(flower1ToFlowerDown1PoseStart, flower1ToFlowerDown1Pose).linear(flower1ToFlowerDown1PoseStart, flower1ToFlowerDown1Pose);
    }

    public Path flowerDown1PoseToShoot2Pose() {
        return Paths.curve(flowerDown1PoseToShoot2PoseStart, flowerDown1PoseToShoot2PoseControl1, flowerDown1PoseToShoot2Pose).linear(flowerDown1PoseToShoot2PoseStart, flowerDown1PoseToShoot2Pose);
    }

    public Path shoot2PoseToFlowerDown2Pose() {
        return Paths.line(shoot2PoseToFlowerDown2PoseStart, shoot2PoseToFlowerDown2Pose).linear(shoot2PoseToFlowerDown2PoseStart, shoot2PoseToFlowerDown2Pose);
    }

    public Path flowerDown2PoseToFlower2() {
        return Paths.line(flowerDown2PoseToFlower2Start, flowerDown2PoseToFlower2).linear(flowerDown2PoseToFlower2Start, flowerDown2PoseToFlower2);
    }

    public Path flower2PoseToFlowerDown2Pose() {
        return Paths.line(flower2PoseToFlowerDown2PoseStart, flower2PoseToFlowerDown2Pose).linear(flower2PoseToFlowerDown2PoseStart, flower2PoseToFlowerDown2Pose);
    }

    public Path flowerDown2PoseToShoot2Pose() {
        return Paths.line(flowerDown2PoseToShoot2PoseStart, flowerDown2PoseToShoot2Pose).linear(flowerDown2PoseToShoot2PoseStart, flowerDown2PoseToShoot2Pose);
    }

    public Path shoot2PoseToPrepForParkPose() {
        return Paths.line(shoot2PoseToPrepForParkPoseStart, shoot2PoseToPrepForParkPose).linear(shoot2PoseToPrepForParkPoseStart, shoot2PoseToPrepForParkPose);
    }

    public Path prepForParkPoseToLandingZone() {
        return Paths.line(prepForParkPoseToLandingZoneStart, prepForParkPoseToLandingZone).linear(prepForParkPoseToLandingZoneStart, prepForParkPoseToLandingZone);
    }
}

