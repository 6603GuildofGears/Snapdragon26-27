package org.firstinspires.ftc.teamcode.pedro.TeleOp.Tuners;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/*
 * Tuning OpMode for the shooter flywheel, intake feed and blocker (gamepad 1, no drive).
 * Uses the same closed-loop flywheel control, blocker timing and feed boost as the match TeleOps.
 *
 *   Dpad up / down      = shooter target rpm +/- 25
 *   Dpad right / left   = feed intake power +/- 0.05
 *   Right bumper        = run / cancel the shoot sequence (same as the TeleOps):
 *                         spin up to the target rpm -> open the blocker -> feed continuously
 *                         (with the boost kicking in after a short delay) -> everything off
 *   Left bumper / left trigger = feed boost rpm +25 / -25 (0 = no boost)
 *   B                   = spin the flywheel at the target rpm without feeding (toggle)
 *   X                   = intake on/off at the feed intake power (toggle, not while shooting)
 *   A                   = blocker open/closed (toggle, not while shooting)
 */

@Disabled
@TeleOp(name = "Shooter Intake Tuner", group = "Tuning")
public class Shooter_Intake_Tuner extends LinearOpMode {

    static final double TICKS_PER_REV = 28.0;

    // Same closed-loop flywheel as the match TeleOps (gains from Flywheel_AutoTuner, in 12V-normalized power):
    // power = KS + KV * target + KP * error - KD * rpm slope + clamped integral
    static final boolean FLYWHEEL_ENCODER_INVERTED = true;
    static final double FLYWHEEL_KS = 0.139521;
    static final double FLYWHEEL_KV = 0.00020656;
    static final double FLYWHEEL_KP = 0.0004974;
    static final double FLYWHEEL_KD = 0.0000040;
    static final double FLYWHEEL_KI = 0.0009947;
    static final double FLYWHEEL_FILTER_TAU_SEC = 0.04;        // low-pass on the noisy hub velocity
    static final double FLYWHEEL_MAX_INTEGRAL = 0.12;          // integral term power cap
    static final double FLYWHEEL_INTEGRATE_WINDOW_RPM = 150.0; // only integrate this close to target

    static final double START_RPM = 2425.0;
    static final double RPM_STEP = 25.0;
    static final double MAX_RPM = 6000.0;

    static final double START_INTAKE_POWER = 0.6;
    static final double INTAKE_STEP = 0.05;

    static final double BLOCKER_OPEN = 0.23;
    static final double BLOCKER_CLOSED = 0.204;

    // Shoot sequence, same timing as the match TeleOps
    static final double SHOOTER_READY_MARGIN_RPM = 100.0; // feed starts once the rpm is at target, up to this far above it (never below)
    static final double SHOOTER_SPINUP_TIMEOUT_SEC = 2.5; // start anyway if the flywheel never reaches the ready rpm
    static final double SHOOTER_AUTO_OFF_SEC = 15.0;      // safety: the sequence ends itself after this long
    static final double BLOCKER_OPEN_WAIT_SEC = 0.25;     // make sure it is fully open before feeding
    static final double FEED_SEC = 3.0;                   // one continuous feed with no pauses
    static final double FEED_BOOST_DELAY_SEC = 0.25;      // feeding this long before the boost kicks in
    static final double START_BOOST_RPM = 100.0;          // extra target rpm while feeding, to offset the drop from fast feeding
    static final double BOOST_STEP = 25.0;

    private enum ShooterState { OFF, SPINNING_UP, OPENING_BLOCKER, FEEDING }

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        Servo blocker = hardwareMap.get(Servo.class, "blocker");
        VoltageSensor batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        flywheel.setDirection(DcMotorEx.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setDirection(DcMotor.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER); // same as the TeleOps, so the feed power matches
        blocker.setDirection(Servo.Direction.REVERSE);

        double targetRpm = START_RPM;
        double feedPower = START_INTAKE_POWER;
        double boostRpm = START_BOOST_RPM;
        boolean manualSpin = false;
        boolean manualIntake = false;
        boolean manualBlocker = false;
        boolean lastUp = false, lastDown = false, lastLeft = false, lastRight = false;
        boolean lastB = false, lastX = false, lastA = false, lastRb = false, lastLb = false, lastLt = false;
        ShooterState shooterState = ShooterState.OFF;
        ElapsedTime stateTimer = new ElapsedTime();
        ElapsedTime shooterTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();
        double filteredRpm = 0.0;
        double flywheelIntegral = 0.0;

        // Sending a position during INIT starts the servo pulses so it holds before Play
        blocker.setPosition(BLOCKER_CLOSED);

        telemetry.addLine("Dpad up/down = shooter rpm +/- 25, Dpad right/left = feed intake power +/- 0.05");
        telemetry.addLine("Right bumper = shoot sequence, Left bumper / trigger = boost +/- 25");
        telemetry.addLine("B = spin flywheel, X = intake, A = blocker (when not shooting)");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            boolean b = gamepad1.b;
            boolean x = gamepad1.x;
            boolean a = gamepad1.a;
            boolean rb = gamepad1.right_bumper;
            boolean lb = gamepad1.left_bumper;
            boolean lt = gamepad1.left_trigger > 0.5;

            if (up && !lastUp) targetRpm += RPM_STEP;
            if (down && !lastDown) targetRpm -= RPM_STEP;
            if (right && !lastRight) feedPower += INTAKE_STEP;
            if (left && !lastLeft) feedPower -= INTAKE_STEP;
            if (lb && !lastLb) boostRpm += BOOST_STEP;
            if (lt && !lastLt) boostRpm -= BOOST_STEP;
            if (b && !lastB) {
                manualSpin = !manualSpin;
                flywheelIntegral = 0;
            }
            if (x && !lastX) manualIntake = !manualIntake;
            if (a && !lastA) manualBlocker = !manualBlocker;
            lastUp = up;
            lastDown = down;
            lastLeft = left;
            lastRight = right;
            lastB = b;
            lastX = x;
            lastA = a;
            lastLb = lb;
            lastLt = lt;

            targetRpm = Range.clip(targetRpm, 0, MAX_RPM);
            feedPower = Range.clip(feedPower, 0, 1);
            boostRpm = Math.max(boostRpm, 0);

            // Right bumper starts the shoot sequence, or cancels it
            if (rb && !lastRb) {
                shooterState = shooterState == ShooterState.OFF ? ShooterState.SPINNING_UP : ShooterState.OFF;
                manualSpin = false;
                flywheelIntegral = 0;
                shooterTimer.reset();
                stateTimer.reset();
            }
            lastRb = rb;
            if (shooterState != ShooterState.OFF && shooterTimer.seconds() >= SHOOTER_AUTO_OFF_SEC) {
                shooterState = ShooterState.OFF;
            }

            double dt = Math.max(loopTimer.seconds(), 0.004);
            if (dt > 0.5) dt = 0.02;
            loopTimer.reset();
            double rawRpm = flywheel.getVelocity() * (FLYWHEEL_ENCODER_INVERTED ? -1 : 1) * 60.0 / TICKS_PER_REV;
            double previousRpm = filteredRpm;
            filteredRpm += (dt / (FLYWHEEL_FILTER_TAU_SEC + dt)) * (rawRpm - filteredRpm);
            double rpmSlope = (filteredRpm - previousRpm) / dt;
            double flywheelRpm = filteredRpm;

            if (shooterState == ShooterState.SPINNING_UP
                    && ((flywheelRpm >= targetRpm && flywheelRpm <= targetRpm + SHOOTER_READY_MARGIN_RPM)
                        || stateTimer.seconds() >= SHOOTER_SPINUP_TIMEOUT_SEC)) {
                shooterState = ShooterState.OPENING_BLOCKER;
                stateTimer.reset();
            } else if (shooterState == ShooterState.OPENING_BLOCKER && stateTimer.seconds() >= BLOCKER_OPEN_WAIT_SEC) {
                shooterState = ShooterState.FEEDING;
                stateTimer.reset();
            } else if (shooterState == ShooterState.FEEDING && stateTimer.seconds() >= FEED_SEC) {
                shooterState = ShooterState.OFF;
            }

            // Intake: feeds the shooter, otherwise it stays off while the sequence runs
            if (shooterState == ShooterState.FEEDING) {
                intake.setPower(feedPower);
            } else if (shooterState != ShooterState.OFF) {
                intake.setPower(0);
            } else {
                intake.setPower(manualIntake ? feedPower : 0);
            }

            // Flywheel: closed loop during a shot (with the feed boost) or the manual spin
            double commandedRpm = 0.0;
            double flywheelPower = 0.0;
            if (shooterState != ShooterState.OFF || manualSpin) {
                // After the first moments of feeding, raise the target to offset the rpm lost to fast feeding
                double boost = shooterState == ShooterState.FEEDING && stateTimer.seconds() >= FEED_BOOST_DELAY_SEC
                        ? boostRpm : 0.0;
                commandedRpm = targetRpm + boost;
                double error = commandedRpm - flywheelRpm;
                if (Math.abs(error) < FLYWHEEL_INTEGRATE_WINDOW_RPM) {
                    flywheelIntegral = Range.clip(flywheelIntegral + FLYWHEEL_KI * error * dt,
                            -FLYWHEEL_MAX_INTEGRAL, FLYWHEEL_MAX_INTEGRAL);
                }
                double power = FLYWHEEL_KS + FLYWHEEL_KV * commandedRpm
                        + FLYWHEEL_KP * error - FLYWHEEL_KD * rpmSlope + flywheelIntegral;
                // Gains are tuned at 12V, so scale for the current battery voltage
                double volts = batteryVoltageSensor.getVoltage();
                double voltageScale = volts > 7.0 ? 12.0 / volts : 1.0;
                flywheelPower = Range.clip(power * voltageScale, 0, 1);
            } else {
                flywheelIntegral = 0;
            }
            flywheel.setPower(flywheelPower);

            // Blocker
            boolean blockerOpen = shooterState == ShooterState.OPENING_BLOCKER
                    || shooterState == ShooterState.FEEDING
                    || (shooterState == ShooterState.OFF && manualBlocker);
            blocker.setPosition(blockerOpen ? BLOCKER_OPEN : BLOCKER_CLOSED);

            telemetry.addData("Shooter", "%s (%.2f s)", shooterState, stateTimer.seconds());
            telemetry.addData("Target rpm", "%.0f (ready %.0f to %.0f)", targetRpm, targetRpm, targetRpm + SHOOTER_READY_MARGIN_RPM);
            telemetry.addData("Commanded rpm", "%.0f (boost %.0f after %.2f s of feeding)", commandedRpm, boostRpm, FEED_BOOST_DELAY_SEC);
            telemetry.addData("Flywheel rpm", "%.0f (raw %.0f) | power %.2f", flywheelRpm, rawRpm, flywheelPower);
            telemetry.addData("Feed intake power", "%.2f", feedPower);
            telemetry.addData("Intake", intake.getPower() != 0 ? "ON" : "OFF");
            telemetry.addData("Blocker", blockerOpen ? "OPEN" : "CLOSED");
            telemetry.addLine("--- Controls (gamepad 1) ---");
            telemetry.addLine("Dpad up/down = rpm +/- 25 | Dpad right/left = feed intake +/- 0.05");
            telemetry.addLine("Right bumper = shoot sequence (press again to cancel)");
            telemetry.addLine("Left bumper / left trigger = boost +/- 25");
            telemetry.addLine("B = spin flywheel | X = intake | A = blocker (when not shooting)");
            telemetry.update();
        }

        flywheel.setPower(0);
        intake.setPower(0);
        blocker.setPosition(BLOCKER_CLOSED);
    }
}
