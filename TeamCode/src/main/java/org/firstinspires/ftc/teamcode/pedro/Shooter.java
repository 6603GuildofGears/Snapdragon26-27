package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/** Flywheel + blocker + intake, with the same shoot sequence the TeleOps use. */
public class Shooter {
    static final double TICKS_PER_REV = 28.0;
    static final double SHOOTER_RPM = 2475.0;
    static final double SPINUP_EXTRA_RPM = -125.0; // extra target rpm while pre-spinning on the way to the shoot pose

    // Flywheel encoder counts negative when driven forward, so the hub's own velocity loop can't be used.
    // The flywheel runs closed loop here instead (gains from Flywheel_AutoTuner, in 12V-normalized power):
    // power = KS + KV * target + KP * error - KD * rpm slope + clamped integral
    static final boolean FLYWHEEL_ENCODER_INVERTED = true;
    static final double FLYWHEEL_KS = 0.139521;
    static final double FLYWHEEL_KV = 0.00020656;
    static final double FLYWHEEL_KP = 0.0004974;
    static final double FLYWHEEL_KD = 0.0000040;
    static final double FLYWHEEL_KI = 0.0009947;
    static final double FLYWHEEL_FILTER_TAU_SEC = 0.04;        // low-pass on the noisy hub velocity
    static final double FLYWHEEL_MAX_INTEGRAL = 0.12;          // integral term power cap
    static final double FLYWHEEL_INTEGRATE_WINDOW_RPM = 112.5; // only integrate this close to target
    static final double SHOOTER_READY_MARGIN_RPM = 50.0; // feed starts once the rpm is at target, up to this far above it (never below)
    static final double SHOOTER_SPINUP_TIMEOUT_SEC = 2; // start anyway if the flywheel never reaches the ready rpm
    static final double SHOOTER_AUTO_OFF_SEC = 15.0;

    static final double BLOCKER_OPEN = 0.24;
    static final double BLOCKER_CLOSED = 0.204;
    static final double BLOCKER_OPEN_WAIT_SEC = 0.125;

    // Same positions as the TeleOps
    static final double FLOWER_BAR_DOWN = 0.7;
    static final double FLOWER_BAR_MID = 0.4;
    static final double FLOWER_BAR_UP = 0.125;

    // Feed: one continuous feed with no pauses
    static final double FEED_INTAKE_POWER = 0.5;
    static final double FEED_SEC = 1;
    // Feed boost offsets the rpm drop from fast feeding. Each set adds its RPM every DELAY_SEC for STEPS steps;
    // the secondary set starts once the primary set has finished.
    static final double PRIMARY_BOOST_RPM = 50.0;
    static final double PRIMARY_BOOST_DELAY_SEC = 0.25;
    static final int PRIMARY_BOOST_STEPS = 1;
    static final double SECONDARY_BOOST_RPM = 50.0;
    static final double SECONDARY_BOOST_DELAY_SEC = 0.125;
    static final int SECONDARY_BOOST_STEPS = 1;

    private final DcMotorEx flywheel;
    private final DcMotor intake;
    private final Servo blocker;
    private final Servo flowerBar;
    private final VoltageSensor voltageSensor;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();
    private boolean active;   // flywheel loop only drives the motor during a shot
    private boolean feeding;
    private boolean preSpinning; // flywheel loop is driven from update() before shoot() takes over
    private double rpmOffset;    // added to SHOOTER_RPM for the next shots, e.g. -50 for a closer pose
    private double filteredRpm;
    private double integral;

    public Shooter(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        intake = hardwareMap.get(DcMotor.class, "intake");
        blocker = hardwareMap.get(Servo.class, "blocker");
        flowerBar = hardwareMap.get(Servo.class, "flowerBar");
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        flywheel.setDirection(DcMotorEx.Direction.FORWARD);
        flywheel.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setDirection(DcMotor.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        blocker.setDirection(Servo.Direction.REVERSE);
        blocker.setPosition(BLOCKER_CLOSED);
        flowerBar.setDirection(Servo.Direction.REVERSE);
        flowerBar.setPosition(FLOWER_BAR_UP);
    }

    public void setFlowerBar(boolean down) {
        flowerBar.setPosition(down ? FLOWER_BAR_DOWN : FLOWER_BAR_UP);
    }

    public void setFlowerBarMid() {
        flowerBar.setPosition(FLOWER_BAR_MID);
    }

    /** Spin up (closed loop), open the blocker, feed continuously, then shut everything off. */
    public Command shoot() {
        Command sequence = race(
                waitMs(SHOOTER_AUTO_OFF_SEC * 1000),
                sequential(
                        instant(this::beginShot),
                        race(waitUntil(this::atSpeed), waitMs(SHOOTER_SPINUP_TIMEOUT_SEC * 1000)),
                        instant(() -> blocker.setPosition(BLOCKER_OPEN)),
                        waitMs(BLOCKER_OPEN_WAIT_SEC * 1000),
                        instant(this::startFeeding),
                        waitMs(FEED_SEC * 1000)));

        // The flywheel loop runs alongside the whole sequence and ends with it
        return sequential(
                race(infinite(this::controlFlywheel), sequence),
                instant(this::stop));
    }

    /** Starts the flywheel closed loop early (e.g. while driving to the shoot spot) so shoot() finds it already at speed. */
    public void spinUp() {
        if (active) return;
        integral = 0;
        feeding = false;
        preSpinning = true;
        active = true;
    }

    /** Runs the intake directly, e.g. 1.0 for full-power intaking. */
    public void setIntakePower(double power) {
        intake.setPower(power);
    }

    /** Keeps the RPM filter in sync while idle, like the all-in-one OpMode loop. */
    public void update() {
        if (active) {
            if (preSpinning) controlFlywheel();
            return;
        }

        double dt = loopDeltaSeconds();
        filteredRpm += (dt / (FLYWHEEL_FILTER_TAU_SEC + dt)) * (readRpm() - filteredRpm);
        integral = 0;
    }

    /** Turns everything off and closes the blocker. Also call this when the OpMode ends. */
    public void stop() {
        active = false;
        preSpinning = false;
        feeding = false;
        integral = 0;
        flywheel.setPower(0);
        intake.setPower(0);
        blocker.setPosition(BLOCKER_CLOSED);
    }

    /** Shifts the shot rpm target (and ready check) from SHOOTER_RPM until changed again. */
    public void setRpmOffset(double offset) {
        rpmOffset = offset;
    }

    /** Filtered flywheel rpm, kept current by update() and the shot loop. */
    public double getRpm() {
        return filteredRpm;
    }

    /** True from the start of a shot until the feed begins (spin-up and blocker opening). */
    public boolean isSpinningUp() {
        return active && !preSpinning && !feeding;
    }

    public boolean isFeeding() {
        return feeding;
    }

    /** Flywheel rpm as a fraction of the current shot target, 0 to 1. */
    public double getSpinProgress() {
        double target = SHOOTER_RPM + rpmOffset;
        return target > 0 ? Range.clip(filteredRpm / target, 0, 1) : 0;
    }

    private double readRpm() {
        return flywheel.getVelocity() * (FLYWHEEL_ENCODER_INVERTED ? -1 : 1) * 60.0 / TICKS_PER_REV;
    }

    private void beginShot() {
        // Keep the integral and filter from a pre-spin so the flywheel doesn't hiccup
        if (!preSpinning) integral = 0;
        preSpinning = false;
        feeding = false;
        intake.setPower(0);
        active = true;
    }

    private void startFeeding() {
        feeding = true;
        feedTimer.reset();
        intake.setPower(FEED_INTAKE_POWER);
    }

    /** Feedforward + PD on the filtered rpm + clamped integral, run every scheduler cycle during a shot. */
    private void controlFlywheel() {
        if (!active) return;

        double dt = loopDeltaSeconds();

        double previousRpm = filteredRpm;
        filteredRpm += (dt / (FLYWHEEL_FILTER_TAU_SEC + dt)) * (readRpm() - filteredRpm);
        double rpmSlope = (filteredRpm - previousRpm) / dt;

        // After the first moments of feeding, raise the target to offset the rpm lost to fast feeding
        double boost = feeding ? feedBoostRpm(feedTimer.seconds()) : 0.0;
        double targetRpm = SHOOTER_RPM + rpmOffset + boost + (preSpinning ? SPINUP_EXTRA_RPM : 0.0);
        double error = targetRpm - filteredRpm;
        if (Math.abs(error) < FLYWHEEL_INTEGRATE_WINDOW_RPM) {
            integral = Range.clip(integral + FLYWHEEL_KI * error * dt,
                    -FLYWHEEL_MAX_INTEGRAL, FLYWHEEL_MAX_INTEGRAL);
        }
        double power = FLYWHEEL_KS + FLYWHEEL_KV * targetRpm
                + FLYWHEEL_KP * error - FLYWHEEL_KD * rpmSlope + integral;

        // Gains are tuned at 12V, so scale for the current battery voltage
        double volts = voltageSensor.getVoltage();
        double voltageScale = volts > 7.0 ? 12.0 / volts : 1.0;
        flywheel.setPower(Range.clip(power * voltageScale, 0, 1));
    }

    /** Primary boost steps first, then the secondary steps once the primary set has finished. */
    private double feedBoostRpm(double feedSeconds) {
        int primarySteps = Math.min((int) (feedSeconds / PRIMARY_BOOST_DELAY_SEC), PRIMARY_BOOST_STEPS);
        double secondaryStart = PRIMARY_BOOST_STEPS * PRIMARY_BOOST_DELAY_SEC;
        int secondarySteps = feedSeconds < secondaryStart ? 0
                : Math.min((int) ((feedSeconds - secondaryStart) / SECONDARY_BOOST_DELAY_SEC), SECONDARY_BOOST_STEPS);
        return primarySteps * PRIMARY_BOOST_RPM + secondarySteps * SECONDARY_BOOST_RPM;
    }

    private double loopDeltaSeconds() {
        double dt = Math.max(loopTimer.seconds(), 0.004);
        if (dt > 0.5) dt = 0.02;
        loopTimer.reset();
        return dt;
    }

    private boolean atSpeed() {
        return filteredRpm >= SHOOTER_RPM + rpmOffset
                && filteredRpm <= SHOOTER_RPM + rpmOffset + SHOOTER_READY_MARGIN_RPM;
    }
}
