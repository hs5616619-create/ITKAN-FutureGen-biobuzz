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
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import org.firstinspires.ftc.teamcode.pedro.Constants;


public abstract class TurretAuto extends LinearOpMode {

    protected abstract boolean blue();   // false = red (path as drawn), true = mirrored

    private static final double TARGET_VELOCITY = 1500.0;   // flywheel ticks per second
    private static final double READY_BELOW = 0, READY_ABOVE = 50;
    private static final double TRANSFER_POWER = -0.8;
    private static final double FLOWER_UP_POS = 1.0, FLOWER_DOWN_POS = 0.6;
    private static final double STOPPER_CLOSED_POS = 0.7, STOPPER_OPEN_POS = 0.0;
    private static final double SPINUP_MS = 1500;      // wait before the very first shot
    private static final double SHOOT_MS = 2000;       // how long the stopper stays open each shot (TUNE for 4 balls)
    private static final double INTAKE_WAIT_MS = 2000; // sit still after pushing into a flower so it intakes
    private static final double SHOT3_WAIT_MS = 2000;  // wait before the last shot

    // ---- turret (keep these the same as TurretTeleopBase) ----
    private static final String TURRET_SERVO_NAME = "turret";
    private static final double TURRET_CENTER_POS = 0.5;
    private static final double TURRET_DEG_PER_UNIT = 180.0;
    private static final double TURRET_SIGN = 1.0;
    private static final double TURRET_MIN_POS = 0.0, TURRET_MAX_POS = 1.0;
    private static final double FIELD_CENTER = 72, MIDLINE_HYSTERESIS = 3.0;
    // true = never shoot while the turret is stuck at the end of its range
    private static final boolean REQUIRE_TURRET_IN_RANGE = false;

    private DcMotor transferLeft, transferRight;
    private DcMotorEx shooterLeft, shooterRight;
    private Servo flowerServo1, flowerServo2, stopperServo, turretServo;

    private boolean feedRequested = false;   // set by shoot()
    private boolean aimTop = false, aimSideInit = false, turretAtLimit = false;

    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---- poses (your path, red side) ----
    private Pose start, shoot1, point2, shoot2, flowerDownDuring, point5, point6, point7, point7Control1;
    private Pose shoot2ThenFlowerDown, wait2000ThenShoot3, point10;
    private Pose flowerUpDuring, flowerUpDuringControl1, point12, point13;
    private Pose hiveTop, hiveBottom;

    // red as drawn; blue is the mirror image
    private Pose p(double x, double y, double deg) {
        return blue() ? poseFactory.of(144 - x, y, 180 - deg) : poseFactory.of(x, y, deg);
    }

    private void buildPoses() {
        start                  = p(58.6835, 8.8445, 180);
        shoot1                 = p(58.5459, 8.8551, 180);
        point2                 = p(9.7, 8.2857, 180);
        shoot2                 = p(33.3329, 8.4887, 180);
        flowerDownDuring       = p(21.8504, 46.8723, 180);
        point5                 = p(12.8165, 46.6229, 180);
        point6                 = p(21.4105, 47.0601, -177.0874);
        point7                 = p(33.2008, 118.185, 90);
        point7Control1         = p(37.6789, 52.1702, 0);
        shoot2ThenFlowerDown   = p(46.6892, 117.9291, 90);
        wait2000ThenShoot3     = p(46.6246, 129.3391, 90);
        point10                = p(41.0619, 117.9211, 90);
        flowerUpDuring         = p(12.3724, 61.5882, 90);
        flowerUpDuringControl1 = p(16.3613, 54.3821, 0);
        point12                = p(12.5667, 94.5354, 90);
        point13                = p(12.6245, 94.3333, 90);

        // the hive points from the teleops (red = x 66, blue = x 78)
        hiveTop    = p(66, 78, 0);
        hiveBottom = p(66, 66, 0);
    }

    // ---- the routine ----
    public Command autoRoutine() {
        return sequential(
                instant(() -> setTransfer(TRANSFER_POWER)),          // intake motors ON, never turned off

                follow(follower, shoot1()),
                waitMs(SPINUP_MS),
                shoot(),                                              // shoot the 4 preload

                follow(follower, path2()),                            // to the garden, intake running
                follow(follower, shoot2()),                           // back to shoot
                shoot(),

                parallel(                                             // flower is down by the end of this path
                        follow(follower, flowerDownDuring()),
                        instant(() -> setFlower(FLOWER_DOWN_POS))
                ),
                follow(follower, path5()),                            // push into the flower
                waitMs(INTAKE_WAIT_MS),                               // sit so it intakes
                follow(follower, path6()),                            // back away
                follow(follower, path7()),                            // drive to the shot
                shoot(),                                              // shoot what we just got

                follow(follower, shoot2ThenFlowerDown()),
                follow(follower, wait2000ThenShoot3()),               // push into the next flower
                waitMs(SHOT3_WAIT_MS),                                // wait, not moving
                shoot(),

                follow(follower, path10()),                           // back away
                parallel(                                             // flower goes up DURING this path
                        follow(follower, flowerUpDuring()),
                        instant(() -> setFlower(FLOWER_UP_POS))
                ),
                follow(follower, path12()),
                follow(follower, path13())                            // push into the parking zone
        );
    }

    // the loop below only opens the stopper while feedRequested is true AND the flywheel is at speed
    private Command shoot() {
        return sequential(
                instant(() -> feedRequested = true),
                waitMs(SHOOT_MS),
                instant(() -> feedRequested = false)
        );
    }

    @Override
    public void runOpMode() {
        buildPoses();

        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        transferLeft  = hardwareMap.get(DcMotor.class, "tl");
        transferRight = hardwareMap.get(DcMotor.class, "tr");
        shooterLeft   = hardwareMap.get(DcMotorEx.class, "sl");
        shooterRight  = hardwareMap.get(DcMotorEx.class, "sr");
        flowerServo1  = hardwareMap.get(Servo.class, "f1");
        flowerServo2  = hardwareMap.get(Servo.class, "f2");
        stopperServo  = hardwareMap.get(Servo.class, "ss");
        turretServo   = hardwareMap.get(Servo.class, TURRET_SERVO_NAME);

        shooterLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterRight.setDirection(DcMotorSimple.Direction.REVERSE);
        transferLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        transferRight.setDirection(DcMotorSimple.Direction.FORWARD);
        flowerServo1.setDirection(Servo.Direction.FORWARD);
        flowerServo2.setDirection(Servo.Direction.REVERSE);
        stopperServo.setDirection(Servo.Direction.FORWARD);
        turretServo.setDirection(Servo.Direction.FORWARD);

        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        setFlower(FLOWER_UP_POS);                 // flower starts UP, goes down during flowerDownDuring
        stopperServo.setPosition(STOPPER_CLOSED_POS);
        turretServo.setPosition(TURRET_CENTER_POS);

        telemetry.addLine(blue() ? "BLUE auto. Ready. Press START." : "RED auto. Ready. Press START.");
        telemetry.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            Pose pose = follower.pose();
            aimTurret(pose);
            bangBang(TARGET_VELOCITY);

            double speed = (shooterLeft.getVelocity() + shooterRight.getVelocity()) / 2.0;
            boolean atSpeed = speed >= TARGET_VELOCITY - READY_BELOW && speed <= TARGET_VELOCITY + READY_ABOVE;
            boolean feeding = feedRequested && atSpeed && !(REQUIRE_TURRET_IN_RANGE && turretAtLimit);
            stopperServo.setPosition(feeding ? STOPPER_OPEN_POS : STOPPER_CLOSED_POS);

            telemetry.addData("x", pose.x());
            telemetry.addData("y", pose.y());
            telemetry.addData("heading (deg)", Math.toDegrees(pose.heading()));
            telemetry.addData("aiming at", aimTop ? "TOP hive" : "BOTTOM hive");
            telemetry.addData("turret", turretAtLimit ? "AT LIMIT" : "locked");
            telemetry.addData("shooter speed", speed);
            telemetry.addData("feeding", feeding);
            telemetry.update();
        }

        // so the teleop knows where the robot ended up
        PoseHandoff.x = follower.pose().x();
        PoseHandoff.y = follower.pose().y();
        PoseHandoff.headingRad = follower.pose().heading();

        setShooterPower(0);
        setTransfer(0);
    }

    // ---- turret: always points at the hive on this half of the field ----
    private void aimTurret(Pose pose) {
        if (!aimSideInit) {
            aimTop = pose.y() >= FIELD_CENTER;
            aimSideInit = true;
        } else if (pose.y() > FIELD_CENTER + MIDLINE_HYSTERESIS) {
            aimTop = true;
        } else if (pose.y() < FIELD_CENTER - MIDLINE_HYSTERESIS) {
            aimTop = false;
        }
        Pose target = aimTop ? hiveTop : hiveBottom;

        double angleToTarget = Math.atan2(target.y() - pose.y(), target.x() - pose.x());
        double errorDeg = Math.toDegrees(AngleUnit.normalizeRadians(angleToTarget - pose.heading()));

        double rawPos = TURRET_CENTER_POS + TURRET_SIGN * errorDeg / TURRET_DEG_PER_UNIT;
        double pos = Math.max(TURRET_MIN_POS, Math.min(TURRET_MAX_POS, rawPos));
        turretAtLimit = Math.abs(rawPos - pos) > 1e-6;
        turretServo.setPosition(pos);
    }

    // BANG-BANG: slower than the target = full power, at or above = no power. Runs EVERY loop.
    private void bangBang(double ticksPerSecond) {
        shooterLeft.setPower(shooterLeft.getVelocity() < ticksPerSecond ? 1.0 : 0);
        shooterRight.setPower(shooterRight.getVelocity() < ticksPerSecond ? 1.0 : 0);
    }

    private void setTransfer(double power) {
        transferLeft.setPower(power);
        transferRight.setPower(power);
    }

    private void setShooterPower(double power) {
        shooterLeft.setPower(power);
        shooterRight.setPower(power);
    }

    private void setFlower(double position) {
        flowerServo1.setPosition(position);
        flowerServo2.setPosition(position);
    }

    // ---- your paths, unchanged (each starts where the last one ended) ----
    public Path shoot1() { return Paths.line(start, shoot1).linear(start, shoot1); }
    public Path path2() { return Paths.line(shoot1, point2).linear(shoot1, point2); }
    public Path shoot2() { return Paths.line(point2, shoot2).linear(point2, shoot2); }
    public Path flowerDownDuring() { return Paths.line(shoot2, flowerDownDuring).linear(shoot2, flowerDownDuring); }
    public Path path5() { return Paths.line(flowerDownDuring, point5).linear(flowerDownDuring, point5); }
    public Path path6() { return Paths.line(point5, point6).reverseTangent(); }
    public Path path7() { return Paths.curve(point6, point7Control1, point7).linear(point6, point7); }
    public Path shoot2ThenFlowerDown() { return Paths.line(point7, shoot2ThenFlowerDown).linear(point7, shoot2ThenFlowerDown); }
    public Path wait2000ThenShoot3() { return Paths.line(shoot2ThenFlowerDown, wait2000ThenShoot3).constant(wait2000ThenShoot3); }
    public Path path10() { return Paths.line(wait2000ThenShoot3, point10).linear(wait2000ThenShoot3, point10); }
    public Path flowerUpDuring() { return Paths.curve(point10, flowerUpDuringControl1, flowerUpDuring).linear(point10, flowerUpDuring); }
    public Path path12() { return Paths.line(flowerUpDuring, point12).constant(point12); }
    public Path path13() { return Paths.line(point12, point13).constant(point13); }
}