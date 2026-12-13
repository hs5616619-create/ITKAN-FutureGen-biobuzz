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
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Second auto path, written for RED. AutoBlue2 flips every pose across the field (x -> 144 - x, heading -> 180 - heading).
 * - intake (flower servos down + transfer motors) turns on at the start and never turns off
 * - flywheel spins the whole auto (bang-bang), the stopper only opens during shoot() when it is up to speed
 * - turret always points at the hive: top half of the field = top hive, bottom half = bottom hive
 * - shots happen at the END of: shoot1, shoot2, intake2ThenShoot3, shoot4
 */
public abstract class TurretAuto2 extends LinearOpMode {

    protected abstract boolean blue();   // false = red (path as drawn), true = mirrored

    // ---- shooting / intake (same numbers as the teleop) ----
    private static final double TARGET_VELOCITY = 1500.0;   // flywheel ticks per second
    private static final double READY_BELOW = 0, READY_ABOVE = 50;
    private static final double TRANSFER_POWER = -0.8;
    private static final double FLOWER_DOWN_POS = 0.6;
    private static final double STOPPER_CLOSED_POS = 0.7, STOPPER_OPEN_POS = 0.0;
    private static final double SPINUP_MS = 1500;   // wait before the very first shot
    private static final double SHOOT_MS = 2000;    // how long the stopper stays open each shot (TUNE)

    // ---- turret ----
    private static final String TURRET_SERVO_NAME = "turret";
    private static final double TURRET_CENTER_POS = 0.5;
    private static final double TURRET_DEG_PER_UNIT = 180.0;
    private static final double TURRET_SIGN = 1.0;
    private static final double TURRET_MIN_POS = 0.0, TURRET_MAX_POS = 1.0;
    // which way the turret points when the servo is at TURRET_CENTER_POS, measured from the FRONT of the robot.
    // 0 = out the front, 180 = out the BACK. Your paths put the hive behind the robot, so 180 is my guess. CHECK IT.
    private static final double TURRET_ZERO_OFFSET_DEG = 180.0;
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
    private Pose start, shoot1, intake1, point3, shoot2Start, shoot2, shoot2Control1, shoot2Control2;
    private Pose intake2ThenShoot3, point6, intake3, intake3Control1, point8;
    private Pose shoot4, shoot4Control1, point10, point11;
    private Pose hiveTop, hiveBottom;

    // red as drawn; blue is the mirror image
    private Pose p(double x, double y, double deg) {
        return blue() ? poseFactory.of(144 - x, y, 180 - deg) : poseFactory.of(x, y, deg);
    }

    private void buildPoses() {
        start             = p(59.9082, 9.7253, 180);
        shoot1            = p(59.7924, 9.392, 180);
        intake1           = p(13.0224, 46.5469, 180);
        point3            = p(22.2676, 46.4494, 180);
        shoot2Start       = p(22.2676, 46.4494, 90);    // heading 90 here is how you drew it
        shoot2            = p(58.8849, 118.1717, 90);
        shoot2Control1    = p(43.378, 97.7621, 0);
        shoot2Control2    = p(25.934, 121.9712, 0);
        intake2ThenShoot3 = p(47.0042, 129.0567, 90);
        point6            = p(47.0381, 120.1607, 90);
        intake3           = p(9.5806, 106.151, 270);
        intake3Control1   = p(15.1459, 131.908, 0);
        point8            = p(32.4335, 104.2147, 270);
        shoot4            = p(34.4689, 11.6431, 270);
        shoot4Control1    = p(24.3527, 0, 0);
        point10           = p(11.9834, 66.1081, 270);
        point11           = p(11.2089, 97.4911, 270);

        // the hive points from the teleops (red = x 66, blue = x 78)
        hiveTop    = p(66, 78, 0);
        hiveBottom = p(66, 66, 0);
    }

    // ---- the routine ----
    public Command autoRoutine() {
        return sequential(
                instant(() -> { setFlower(FLOWER_DOWN_POS); setTransfer(TRANSFER_POWER); }),   // intake ON, never turned off

                follow(follower, shoot1()),
                waitMs(SPINUP_MS),
                shoot(),                                   // shot 1

                follow(follower, intake1()),
                follow(follower, path3()),
                follow(follower, shoot2()),
                shoot(),                                   // shot 2

                follow(follower, intake2ThenShoot3()),
                shoot(),                                   // shot 3

                follow(follower, path6()),
                follow(follower, intake3()),
                follow(follower, path8()),
                follow(follower, shoot4()),
                shoot(),                                   // shot 4

                follow(follower, path10()),
                follow(follower, path11())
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

        stopperServo.setPosition(STOPPER_CLOSED_POS);
        turretServo.setPosition(TURRET_CENTER_POS);

        telemetry.addLine(blue() ? "BLUE auto 2. Ready. Press START." : "RED auto 2. Ready. Press START.");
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

        // angle to the hive, measured from the direction the turret points at its center position
        double angleToTarget = Math.atan2(target.y() - pose.y(), target.x() - pose.x());
        double errorDeg = Math.toDegrees(AngleUnit.normalizeRadians(
                angleToTarget - pose.heading() - Math.toRadians(TURRET_ZERO_OFFSET_DEG)));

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
    public Path intake1() { return Paths.line(shoot1, intake1).linear(shoot1, intake1); }
    public Path path3() { return Paths.line(intake1, point3).linear(intake1, point3); }
    public Path shoot2() { return Paths.curve(shoot2Start, shoot2Control1, shoot2Control2, shoot2).linear(shoot2Start, shoot2); }
    public Path intake2ThenShoot3() { return Paths.line(shoot2, intake2ThenShoot3).linear(shoot2, intake2ThenShoot3); }
    public Path path6() { return Paths.line(intake2ThenShoot3, point6).linear(intake2ThenShoot3, point6); }
    public Path intake3() { return Paths.curve(point6, intake3Control1, intake3).linear(point6, intake3); }
    public Path path8() { return Paths.line(intake3, point8).linear(intake3, point8); }
    public Path shoot4() { return Paths.curve(point8, shoot4Control1, shoot4).linear(point8, shoot4); }
    public Path path10() { return Paths.line(shoot4, point10).constant(point10); }
    public Path path11() { return Paths.line(point10, point11).constant(point11); }
}