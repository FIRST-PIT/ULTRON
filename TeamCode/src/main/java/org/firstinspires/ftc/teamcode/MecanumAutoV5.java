package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import java.util.Locale;

/**
 * Autonomous: drive forward 8 ft, then slide left 4 ft (no gamepad: press START and it runs by itself).
 *
 * Built on MecanumAutoV2: same motor directions, mecanum mix, Pinpoint setup and telemetry.
 *
 * Each step has three phases:
 *   1. DRIVE: forward / strafe command through mecanumDrive(). Power drops from POWER to MIN_POWER
 *      over the last SLOW_DOWN_MM. Ends when the Pinpoint has measured the step's distance.
 *   2. SETTLE: brake, wait COAST_SEC for the robot to stop rolling, then measure again. If it is
 *      more than TOLERANCE_MM past or short of the mark, creep back or forward at MIN_POWER until it
 *      is within TOLERANCE_MM (or SETTLE_TIMEOUT_SEC runs out). This is what makes the 8 ft exact:
 *      the robot always rolls a little after braking.
 *   3. PAUSE before the next step.
 * During DRIVE and SETTLE a heading hold keeps the heading the robot had at START (h 0):
 * rotate = HEADING_KP * h. On this robot HEADING_KP is negative: with +0.02 the correction made the
 * turn worse (Dec 1, 2026: the robot turned after about 1 ft until the 15 deg stop). If the heading
 * gets MAX_HEADING_ERROR_DEG off, the run stops and says so. HEADING_KP 0 turns the hold off.
 *
 * Distance never depends on the pod signs: DRIVE uses the size of the move, and SETTLE measures
 * along the direction the robot actually moved. It does depend on POD_TICKS_PER_MM (see there).
 *
 * The robot drives toward the end the code calls its front: if it goes "backward", turn it around.
 * Config names: frontLeft, frontRight, backLeft, backRight (motors), pinpoint (I2C).
 * Without the Pinpoint the robot does not drive (a timed 8 ft would be far off).
 */
@Autonomous(name = "Mecanum Auto V3", group = "Test")
public class MecanumAutoV3 extends OpMode {

    private static final double POWER = 0.4;                  // wheel power while far from the mark
    private static final double MIN_POWER = 0.2;              // power near the mark and for SETTLE moves
    private static final double SLOW_DOWN_MM = 300.0;         // start slowing down this far from the mark
    private static final double TOLERANCE_MM = 15.0;          // SETTLE: end within this of the mark (about 0.6 in)
    private static final double COAST_SEC = 0.3;              // SETTLE: wheels off this long before measuring
    private static final double SETTLE_TIMEOUT_SEC = 2.0;     // SETTLE: give up fixing after this long
    private static final double HEADING_KP = -0.02;           // rotate power per degree of heading error (negative: see top)
    private static final double MAX_HEADING_CORRECTION = 0.15; // cap on the heading-hold rotate power
    private static final double MAX_HEADING_ERROR_DEG = 15.0; // stop the run if the heading gets this far off
    private static final double PAUSE_SEC = 0.5;              // wheels stopped between steps

    // Pod ticks per mm: the number every distance depends on. The robot has goBILDA 4-Bar pods
    // (32 mm wheel, 2000 ticks per turn): 2000 / (pi * 32) = 19.894, goBILDA's own value.
    // To check it on the robot:
    //   1. Mark the start on the floor at one point of the robot (for example its front edge).
    //   2. Run V3. When it says DONE, tape-measure how far that point moved on the Forward step, in mm.
    //   3. The DONE screen shows "Check pods: <ticks> / (tape mm ...) should be about 19.89".
    //      If that division gives a clearly different number, put it here and run again.
    // The raw pod ticks don't depend on this setting, so one run is enough.
    private static final double POD_TICKS_PER_MM = 19.89436789;

    // Same convention as MecanumAutoV2: forward + = forward, strafe + = right.
    private static final Step[] STEPS = {
            new Step("Forward 8 ft", 1,  0, 8 * 12 * 25.4, 10.0),   // 2438.4 mm
            new Step("Left 4 ft",    0, -1, 4 * 12 * 25.4 + 50,  8.0),   // 1269.2 mm (+5 cm)
    };

    private static final int PAUSE = 0, DRIVE = 1, SETTLE = 2;

    private DcMotor frontLeft, frontRight, backLeft, backRight;
    private GoBildaPinpointDriver odo;   // null if the Pinpoint is missing

    // Last powers sent to the wheels, kept for telemetry.
    private double leftFrontPower, rightFrontPower, leftBackPower, rightBackPower;

    private int stepIndex = 0;
    private int phase = PAUSE;
    private double phaseStartSec;
    private double startX, startY;            // pose when the current step started (mm)
    private int startEncX, startEncY;         // raw pod ticks when the current step started
    private double dirX, dirY;                // direction the robot actually moved this step (unit vector)
    private double inToleranceSinceSec = -1;  // SETTLE: when the robot last came within TOLERANCE_MM
    private String stopReason = null;         // set if the run ended early
    private final String[] results = new String[STEPS.length];
    private final int[] podTicks = new int[STEPS.length];  // raw ticks of each step's pod (X for forward, Y for strafe)

    @Override
    public void init() {
        // Names must match the Driver Station configuration exactly.
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        // Front motors are mounted opposite to back motors on this chassis.
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : new DcMotor[]{frontLeft, frontRight, backLeft, backRight}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        try {
            odo = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
            odo.setOffsets(0, 0, DistanceUnit.MM);  // heading hold keeps turns small, so 0 is close enough
            odo.setEncoderResolution(POD_TICKS_PER_MM, DistanceUnit.MM);
            odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    GoBildaPinpointDriver.EncoderDirection.FORWARD);
            odo.resetPosAndIMU();   // robot must be still during INIT
        } catch (Exception e) {
            odo = null;
        }
    }

    @Override
    public void init_loop() {
        telemetry.addData("Pinpoint", odo == null ? "MISSING - robot will NOT drive" : "OK");
        if (odo != null) {
            odo.update();
            Pose2D pose = odo.getPosition();
            telemetry.addData("Pose", "x %.0f  y %.0f mm  h %.1f deg",
                    pose.getX(DistanceUnit.MM), pose.getY(DistanceUnit.MM),
                    pose.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Pods raw", "X %d  Y %d ticks", odo.getEncoderX(), odo.getEncoderY());
        }
        telemetry.addData("POD_TICKS_PER_MM", "%.2f", POD_TICKS_PER_MM);
        telemetry.addLine("V3: Forward 8 ft, then slide Left 4 ft. Press START.");
        telemetry.addLine("Mark the start, and clear about 9 ft ahead and 5 ft to the left.");
        telemetry.update();
    }

    @Override
    public void start() {
        // Zero the pose at START, so a hand push during INIT doesn't carry into the run.
        if (odo != null) odo.setPosition(new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, 0));
        else stopReason = "Pinpoint missing, did not drive";
        phaseStartSec = getRuntime();
    }

    @Override
    public void loop() {
        double x = 0, y = 0, h = 0;
        int encX = 0, encY = 0  ;
        if (odo != null) {
            odo.update();
            Pose2D pose = odo.getPosition();
            x = pose.getX(DistanceUnit.MM);
            y = pose.getY(DistanceUnit.MM);
            h = AngleUnit.normalizeDegrees(pose.getHeading(AngleUnit.DEGREES));
            encX = odo.getEncoderX();
            encY = odo.getEncoderY();
        }
        double now = getRuntime();

        if (stopReason != null || stepIndex >= STEPS.length) {
            stopWheels();
            telemetry.addLine(stopReason == null ? "DONE" : "STOPPED: " + stopReason);
            telemetry.addData("Pose", "x %.0f  y %.0f mm  h %.1f deg", x, y, h);
            showResults();
            if (results[0] != null) {
                telemetry.addLine(String.format(Locale.US,
                        "Check pods: %d ticks / (tape mm of the %s move) should be about %.2f",
                        podTicks[0], STEPS[0].name, POD_TICKS_PER_MM));
            }
            telemetry.update();
            return;
        }

        Step step = STEPS[stepIndex];
        double dx = x - startX;
        double dy = y - startY;
        double travelled = Math.hypot(dx, dy);   // size of the move, whatever the pod signs
        double rotate = 0;

        if (phase == PAUSE) {
            stopWheels();
            travelled = 0;
            if (now - phaseStartSec >= PAUSE_SEC) {
                startX = x;
                startY = y;
                startEncX = encX;
                startEncY = encY;
                dirX = 0;
                dirY = 0;
                phaseStartSec = now;
                phase = DRIVE;
                mecanumDrive(POWER * step.forward, POWER * step.strafe, 0);
            }
        } else if (Math.abs(h) >= MAX_HEADING_ERROR_DEG) {
            stopReason = String.format(Locale.US,
                    "heading %+.1f deg. If it grew while correcting, flip the sign of HEADING_KP.", h);
            finishStep(" (heading off)", travelled, dx, dy, h, encX, encY, now);
        } else if (phase == DRIVE) {
            // Remember which way the robot is really moving; SETTLE measures along it.
            if (travelled > 50) {
                dirX = dx / travelled;
                dirY = dy / travelled;
            }
            double remaining = step.distanceMm - travelled;
            if (remaining <= 0) {
                stopWheels();
                phase = SETTLE;
                phaseStartSec = now;
                inToleranceSinceSec = -1;
            } else if (now - phaseStartSec >= step.timeoutSec) {
                finishStep(" (timed out)", travelled, dx, dy, h, encX, encY, now);
            } else {
                double power = MIN_POWER + (POWER - MIN_POWER) * Range.clip(remaining / SLOW_DOWN_MM, 0, 1);
                rotate = headingHold(h);
                mecanumDrive(power * step.forward, power * step.strafe, rotate);
            }
        } else {  // SETTLE
            // Signed distance along the way the robot moved: past the mark gives a negative error.
            double progress = dx * dirX + dy * dirY;
            double error = step.distanceMm - progress;   // + = short of the mark, - = past it
            travelled = progress;
            boolean inTolerance = Math.abs(error) <= TOLERANCE_MM;
            if (!inTolerance) inToleranceSinceSec = -1;

            if (inTolerance) {
                stopWheels();
                if (inToleranceSinceSec < 0) inToleranceSinceSec = now;
                // Done once it has stayed within tolerance with the wheels off (it may still roll).
                if (now - inToleranceSinceSec >= COAST_SEC) {
                    finishStep("", progress, dx, dy, h, encX, encY, now);
                }
            } else if (now - phaseStartSec >= SETTLE_TIMEOUT_SEC) {
                finishStep(String.format(Locale.US, " (off by %+.0f mm)", -error),
                        progress, dx, dy, h, encX, encY, now);
            } else if (now - phaseStartSec < COAST_SEC) {
                stopWheels();   // let it stop rolling before deciding which way to fix
            } else {
                double sign = Math.signum(error);   // + = creep on, - = back up
                rotate = headingHold(h);
                mecanumDrive(sign * MIN_POWER * step.forward, sign * MIN_POWER * step.strafe, rotate);
            }
        }

        telemetry.addData("Step", "%d of %d: %s %s", stepIndex + 1, STEPS.length, step.name,
                phase == PAUSE ? "(paused)" : phase == DRIVE ? "(driving)" : "(settling)");
        telemetry.addData("Wheels FL FR BL BR", "%+.2f %+.2f %+.2f %+.2f",
                leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
        telemetry.addData("Distance", "%.0f of %.0f mm", travelled, step.distanceMm);
        telemetry.addData("Heading hold", "rotate %+.2f", rotate);
        telemetry.addData("Pose", "x %.0f  y %.0f mm  h %.1f deg", x, y, h);
        showResults();
        telemetry.update();
    }

    @Override
    public void stop() {
        stopWheels();
    }

    /** Stops the wheels, records the step's result and moves on to the next step's pause. */
    private void finishStep(String tag, double movedMm, double dx, double dy, double h,
                            int encX, int encY, double now) {
        stopWheels();
        Step step = STEPS[stepIndex];
        podTicks[stepIndex] = step.forward != 0 ? Math.abs(encX - startEncX) : Math.abs(encY - startEncY);
        results[stepIndex] = String.format(Locale.US,
                "expect %.0f mm | got %.0f mm (x %+.0f, y %+.0f), h %+.1f deg, %s pod %d ticks%s",
                step.distanceMm, movedMm, dx, dy, h, step.forward != 0 ? "X" : "Y",
                podTicks[stepIndex], tag);
        stepIndex++;
        phase = PAUSE;
        phaseStartSec = now;
    }

    private double headingHold(double h) {
        return Range.clip(HEADING_KP * h, -MAX_HEADING_CORRECTION, MAX_HEADING_CORRECTION);
    }

    /**
     * Mecanum mix, copied from the goBILDA mecanum StarterBot TeleOp sample (same as MecanumAutoV2).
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

    /** One move: a forward / strafe command and how far to go. */
    private static final class Step {
        final String name;
        final double forward;      // + = forward
        final double strafe;       // + = right
        final double distanceMm;   // how far to move
        final double timeoutSec;   // safety stop for the DRIVE phase

        Step(String name, double forward, double strafe, double distanceMm, double timeoutSec) {
            this.name = name;
            this.forward = forward;
            this.strafe = strafe;
            this.distanceMm = distanceMm;
            this.timeoutSec = timeoutSec;
        }
    }
}
