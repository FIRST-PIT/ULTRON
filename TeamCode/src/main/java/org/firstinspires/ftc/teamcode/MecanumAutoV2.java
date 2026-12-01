package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.Locale;

/**
 * Autonomous wheel direction test (no gamepad: press START and it runs by itself).
 * Steps: Forward, Left, Back, Right 0.5 ft each, then Turn right 90 deg, at a fixed power.
 *
 * There is no steering or correction. Each step sends a fixed forward / strafe / rotate command
 * through mecanumDrive() and holds it. The mix and motor directions are copied from the goBILDA
 * mecanum StarterBot sample (BioBuzzStarterbotTeleopMecanum). A wrong motor direction shows up as
 * the wrong motion instead of being fought by a controller.
 *
 * A move step ends when the Pinpoint has measured 0.5 ft of travel in any direction; the turn
 * ends when the heading has changed 90 deg either way. Each step also has a safety timeout.
 * The robot then brakes and pauses before the next step.
 *
 * After each step the Driver Station shows what the Pinpoint measured. On a correct robot:
 *   Forward x +152, Left y +152, Back x -152, Right y -152 (heading near 0 on all four),
 *   Turn right: the robot spins clockwise and h reads about -90.
 *
 * During INIT the screen shows the live Pinpoint pose, so the pods can be checked by pushing the
 * robot by hand: 12 in forward should read x about +305, 12 in left y about +305. The pose is
 * zeroed again at START.
 *
 * Config names: frontLeft, frontRight, backLeft, backRight (motors), pinpoint (I2C).
 * Without the Pinpoint the wheels still run, each step until its timeout.
 */
@Autonomous(name = "Mecanum Auto V2", group = "Test")
public class MecanumAutoV2 extends OpMode {

    private static final double POWER = 0.4;             // wheel power for every step
    private static final double STEP_MM = 152.4;         // 0.5 ft
    private static final double STEP_TIMEOUT_SEC = 1.0;  // safety stop for each 0.5 ft move
    private static final double TURN_DEG = 90.0;         // turn step stops after this much heading change
    private static final double TURN_TIMEOUT_SEC = 2.0;  // safety stop for the turn
    private static final double PAUSE_SEC = 0.5;         // wheels stopped between steps

    // Forward / strafe / rotate command for each step, same convention as the goBILDA sample:
    // forward + = forward, strafe + = right, rotate + = clockwise.
    // mecanumDrive() turns it into the four wheel powers.
    private static final Step[] STEPS = {
            new Step("Forward",    "x +152, y 0",         1,  0, 0),
            new Step("Left",       "x 0, y +152",         0, -1, 0),
            new Step("Back",       "x -152, y 0",        -1,  0, 0),
            new Step("Right",      "x 0, y -152",         0,  1, 0),
            new Step("Turn right", "spins clockwise, h -90", 0, 0, 1),
    };

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private GoBildaPinpointDriver odo;   // null if the Pinpoint is missing

    // Last powers sent to the wheels, kept for telemetry (as in the goBILDA sample).
    private double leftFrontPower, rightFrontPower, leftBackPower, rightBackPower;

    private int stepIndex = 0;
    private boolean driving = false;     // false = pausing before the next step
    private double phaseStartSec;
    private double startX, startY, startH;   // pose when the current step started (mm, deg)
    private final String[] results = new String[STEPS.length];

    @Override
    public void init() {
        // Names must match the Driver Station configuration exactly.
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        // The directions under test.
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);  // stop crisply between steps
        }

        try {
            odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
            odo.setOffsets(0, 0, DistanceUnit.MM);  // offsets only matter when turning; none here
            odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.FORWARD);
            odo.resetPosAndIMU();   // robot must be still during INIT
        } catch (Exception e) {
            odo = null;
        }

    }

    @Override
    public void init_loop() {
        // Hand-push pod check: while in INIT, push the robot by hand and watch x / y change.
        telemetry.addData("Pinpoint", odo == null ? "MISSING - steps run on time only" : "OK");
        if (odo != null) {
            odo.update();
            Pose2D pose = odo.getPosition();
            telemetry.addData("Pose", "x %.0f  y %.0f mm  h %.1f deg",
                    pose.getX(DistanceUnit.MM), pose.getY(DistanceUnit.MM),
                    pose.getHeading(AngleUnit.DEGREES));
        }
        telemetry.addLine("Wheel test: Forward, Left, Back, Right 0.5 ft, then Turn right 90. Press START.");
        telemetry.addLine("Pod check: push by hand now. Forward 12 in -> x about +305, left 12 in -> y about +305.");
        telemetry.update();
    }

    @Override
    public void start() {
        // Zero the pose at START, so a hand-push check during INIT doesn't carry into the test.
        if (odo != null) odo.setPosition(new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, 0));
        phaseStartSec = getRuntime();
    }

    @Override
    public void loop() {
        if (odo != null) odo.update();
        double x = 0, y = 0, h = 0;
        if (odo != null) {
            Pose2D pose = odo.getPosition();
            x = pose.getX(DistanceUnit.MM);
            y = pose.getY(DistanceUnit.MM);
            h = pose.getHeading(AngleUnit.DEGREES);
        }
        double now = getRuntime();

        if (stepIndex >= STEPS.length) {
            stopWheels();
            telemetry.addLine("DONE");
            telemetry.addData("Pose", "x %.0f  y %.0f mm  h %.1f deg", x, y, h);
            showResults();
            telemetry.update();
            return;
        }

        Step step = STEPS[stepIndex];

        if (!driving) {
            stopWheels();
            if (now - phaseStartSec >= PAUSE_SEC) {
                startX = x;
                startY = y;
                startH = h;
                phaseStartSec = now;
                driving = true;
                mecanumDrive(POWER * step.forward, POWER * step.strafe, POWER * step.rotate);
            }
        } else {
            double dx = x - startX;
            double dy = y - startY;
            double dh = AngleUnit.normalizeDegrees(h - startH);
            boolean turning = step.rotate != 0;
            // Stop on the size of the change, not its sign, so a wrong sign can't make it run on.
            boolean reached = odo != null
                    && (turning ? Math.abs(dh) >= TURN_DEG : Math.hypot(dx, dy) >= STEP_MM);
            boolean timedOut = now - phaseStartSec >= (turning ? TURN_TIMEOUT_SEC : STEP_TIMEOUT_SEC);
            if (reached || timedOut) {
                stopWheels();
                results[stepIndex] = String.format(Locale.US,
                        "expect %s | got x %+.0f, y %+.0f, h %+.1f deg%s",
                        step.expect, dx, dy, dh, reached ? "" : " (timed out)");
                stepIndex++;
                phaseStartSec = now;
                driving = false;
            }
        }

        telemetry.addData("Step", "%d of %d: %s %s", stepIndex + 1, STEPS.length, step.name,
                driving ? "(driving)" : "(paused)");
        telemetry.addData("Wheels FL FR BL BR", "%+.2f %+.2f %+.2f %+.2f",
                leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
        telemetry.addData("Pose", "x %.0f  y %.0f mm  h %.1f deg", x, y, h);
        showResults();
        telemetry.update();
    }

    @Override
    public void stop() {
        stopWheels();
    }

    /**
     * Mecanum mix, copied from the goBILDA mecanum StarterBot TeleOp sample.
     * forward + = forward, strafe + = right, rotate + = clockwise.
     */
    private void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        frontLeft.setPower(leftFrontPower);
        frontRight.setPower(rightFrontPower);
        backLeft.setPower(leftBackPower);
        backRight.setPower(rightBackPower);
    }

    private void stopWheels() {
        mecanumDrive(0, 0, 0);
    }

    private void showResults() {
        for (int i = 0; i < STEPS.length; i++) {
            if (results[i] != null) telemetry.addData(STEPS[i].name, results[i]);
        }
    }

    /** One test step: a forward / strafe / rotate command, and what the Pinpoint should measure. */
    private static final class Step {
        final String name;
        final String expect;
        final double forward;   // + = forward
        final double strafe;    // + = right
        final double rotate;    // + = clockwise

        Step(String name, String expect, double forward, double strafe, double rotate) {
            this.name = name;
            this.expect = expect;
            this.forward = forward;
            this.strafe = strafe;
            this.rotate = rotate;
        }
    }
}
