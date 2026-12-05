package org.firstinspires.ftc.teamcode.pedro.TeleOp.Tuners;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver.Artboard;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver.LayerHeight;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;

import java.util.Arrays;
import java.util.List;


/*
 * ALL CONTROLS ON GAMEPAD 1 (field-centric drive by default; Back toggles robot-relative).
 * During INIT press B for Red tags (30-37) or X for Blue tags (38-45). Defaults to Red.
 *
 *   Sticks          drive / turn
 *   Back            toggle field-centric / robot-relative drive
 *   Y               reset gyro heading (sets the field-centric "forward")
 *   X               toggle Limelight aim-lock
 *   Right bumper    shoot: spin up (closed-loop rpm), open blocker, feed; press again to stop
 *   Left bumper     intake in (also runs automatically while the flower bar is down)
 *   Left trigger    intake reverse (overrides the automatic intake)
 *   Right trigger   shooter reverse
 *   A (hold)        slug: slower translation (0.5 instead of 0.8), turn speed unchanged
 *   B               toggle flower bar up/down
 *
 * Intake distance sensor (hardware config name: "intakeDistance"): while intake is held, the driver's controller
 * rumbles once a ball has been in range (under 3.5 in) for 0.25 s. The sensor never stops the intake.
 *
 * Aim-lock turns the robot to stay pointed at the middle of a BIOBUZZ CELL's 4 AprilTags
 * while you drive. Moving the right stick overrides it; let go and it re-locks onto the most
 * centered CELL. Hardware config name: "limelight". Driving works without it.
 */
@TeleOp(name = "Snapdragon Solo Slug", group = "Nitro")
public class Snapdragon_Solo_Slug extends LinearOpMode {

    private static final double TICKS_PER_REV = 28.0;

    // ---- Aim-lock tuning ----
    static final int    LIMELIGHT_PIPELINE = 0;   // pipeline set up for AprilTags
    static final double AIM_GAIN           = 0.02; // turn power per degree of error
    static final double AIM_MAX_TURN       = 0.5;
    static final double AIM_DEADBAND       = 1.0;  // degrees
    static final double LOST_TIMEOUT_SEC   = 1.0;  // then switch to the most centered CELL
    static final double OVERRIDE_DEADBAND  = 0.1;  // right stick past this = driver override

    // Turn needed per unit of strafe: strafe * STRAFE_TURN_INCHES / distance
    static final double STRAFE_TURN_INCHES = 11.0;
    static final double DEFAULT_DISTANCE_IN = 60.0;
    static final double MIN_DISTANCE_IN     = 18.0;

    // Chosen during INIT: B = Red (30-37), X = Blue (38-45)
    private int firstTagId = 30;
    private int lastTagId  = 37;

    static final double FLOWER_BAR_DOWN = 0.7;
    static final double FLOWER_BAR_UP   = 0.125;

    static final double DRIVE_SPEED = 0.8;
    static final double SLUG_SPEED = 0.25;
    // A stick command that speeds up (or reverses) by more than this ramps in halving steps (0.5, 0.75, 0.875, ... of the change) to limit voltage sag; anything else applies instantly
    static final double HARMONIC_RAMP_THRESHOLD = 0.5;
    static final double HARMONIC_RAMP_TIME_SEC = 0.1;
    static final int HARMONIC_RAMP_STEPS = 5; // 0.5, 0.75, 0.875, 0.9375, 0.96875, then full target
    // Measured peak rpm (FL 5186, BL 5186, FR 5314, BR 5229) matched to the slowest motor
    static final double DRIVE_SCALE_FL = 0.965;
    static final double DRIVE_SCALE_BL = 1.0;
    static final double DRIVE_SCALE_FR = 0.927;
    static final double DRIVE_SCALE_BR = 0.929;
    static final double SHOOTER_RPM = 2425.0;
    static final double LOW_BATTERY_VOLTS = 12.75;      // below this resting voltage the shot rpm goes up
    static final double LOW_BATTERY_RPM_ADJUST = 75.0;
    // Distance to the tag picks the shot rpm: closer than LOW = rpm down, farther than HIGH = rpm up, in between = base
    static final double SHOT_DISTANCE_LOW_IN = 49.0;
    static final double SHOT_DISTANCE_HIGH_IN = 63.0;
    static final double SHOT_DISTANCE_RPM_ADJUST = 50.0;

    // Flywheel encoder counts negative when driven forward, so the hub's own velocity loop can't be used.
    // The flywheel runs closed loop here instead (gains from Flywheel_AutoTuner, in 12V-normalized power):
    // power = KS + KV * target + KP * error - KD * rpm slope + clamped integral
    static final boolean FLYWHEEL_ENCODER_INVERTED = true;
    static final double FLYWHEEL_KS = 0.139521;
    static final double FLYWHEEL_KV = 0.00020656;
    static final double FLYWHEEL_KP = 0.0004974;
    static final double FLYWHEEL_KD = 0.0000040;
    static final double FLYWHEEL_KI = 0.0009947;
    static final double FLYWHEEL_FILTER_TAU_SEC = 0.04;   // low-pass on the noisy hub velocity
    static final double FLYWHEEL_MAX_INTEGRAL = 0.12;     // integral term power cap
    static final double FLYWHEEL_INTEGRATE_WINDOW_RPM = 150.0; // only integrate this close to target
    static final double SHOOTER_READY_MARGIN_RPM = 100.0; // sequence starts once the rpm is at target, up to this far above it (never below)
    static final double SHOOTER_RPM_STEP = 25.0;           // stick-button rpm adjustment
    static final double SHOOTER_AUTO_OFF_SEC = 15.0; // safety: shooter turns itself off this long after it was started
    static final double BLOCKER_OPEN = 0.23;
    static final double BLOCKER_CLOSED = 0.204;
    static final double BLOCKER_OPEN_WAIT_SEC = 0.25; // make sure it is fully open before feeding
    static final double SHOOTER_SPINUP_TIMEOUT_SEC = 2.0; // start anyway if the flywheel never reaches the ready rpm

    // Feed sequence: one continuous feed with no pauses
    static final double FEED_INTAKE_POWER = 0.6;
    static final double FEED_SEC = 3.0;
    // Feed boost offsets the rpm drop from fast feeding. Each set adds its RPM every DELAY_SEC for STEPS steps;
    // the secondary set starts once the primary set has finished.
    static final double PRIMARY_BOOST_RPM = 50.0;
    static final double PRIMARY_BOOST_DELAY_SEC = 0.25;
    static final int PRIMARY_BOOST_STEPS = 1;
    static final double SECONDARY_BOOST_RPM = 50.0;
    static final double SECONDARY_BOOST_DELAY_SEC = 0.125;
    static final int SECONDARY_BOOST_STEPS = 1;

    static double feedBoostRpm(double feedSeconds) {
        int primarySteps = Math.min((int) (feedSeconds / PRIMARY_BOOST_DELAY_SEC), PRIMARY_BOOST_STEPS);
        double secondaryStart = PRIMARY_BOOST_STEPS * PRIMARY_BOOST_DELAY_SEC;
        int secondarySteps = feedSeconds < secondaryStart ? 0
                : Math.min((int) ((feedSeconds - secondaryStart) / SECONDARY_BOOST_DELAY_SEC), SECONDARY_BOOST_STEPS);
        return primarySteps * PRIMARY_BOOST_RPM + secondarySteps * SECONDARY_BOOST_RPM;
    }

    // Reverse pulse on stick release to cancel momentum
    static final double BRAKE_PULSE_POWER = 0.1;
    static final double BRAKE_PULSE_SEC = 0.25;
    static final double BRAKE_STOPPED_IN_PER_SEC = 2.0; // end the pulse early below this speed
    static final int CELL_COUNT   = 4;

    // ---- Intake distance sensor (ball detection) ----
    static final String DISTANCE_SENSOR_NAME = "intakeDistance";
    static final double DISTANCE_MAX_IN      = 12.0; // out-of-range readings are clipped to this
    static final double BALL_RANGE_IN        = 3.5;  // a reading closer than this means a ball is in front of the sensor
    static final double BALL_SEEN_RUMBLE_SEC = 0.125; // ball in range this long while intaking rumbles the controller
    static final String PRISM_NAME = "prism";
    static final double LED_FULL_SEC = 1.0;           // sensor in range this long starts the green flash sequence
    static final double LED_FLASH_SEC = 0.15;         // length of each on / off step in the sequence

    private int lockedCell = -1; // -1 = none yet
    private final ElapsedTime lostTimer = new ElapsedTime();
    private double targetTx;
    private int targetTagCount;
    private double targetDistance = DEFAULT_DISTANCE_IN;

    private enum ShooterState { OFF, SPINNING_UP, OPENING_BLOCKER, FEEDING }

    @Override
    public void runOpMode() throws InterruptedException {
        // Drive motors
        DcMotor frontLeftMotor = hardwareMap.get(DcMotor.class, "frontLeftMotor");
        DcMotor backLeftMotor = hardwareMap.get(DcMotor.class, "backLeftMotor");
        DcMotor frontRightMotor = hardwareMap.get(DcMotor.class, "frontRightMotor");
        DcMotor backRightMotor = hardwareMap.get(DcMotor.class, "backRightMotor");

        // Other motors and servos
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        VoltageSensor batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();
        Servo blocker = hardwareMap.get(Servo.class, "blocker");
        Servo flowerBar = hardwareMap.get(Servo.class, "flowerBar");

        // Pinpoint
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.resetPosAndIMU();

        // Motor directions
        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        backRightMotor.setDirection(DcMotor.Direction.REVERSE);

        intake.setDirection(DcMotor.Direction.FORWARD);
        flywheel.setDirection(DcMotorEx.Direction.FORWARD);
        blocker.setDirection(Servo.Direction.REVERSE);
        flowerBar.setDirection(Servo.Direction.REVERSE);

        // Motor modes
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Brake when there is no drive input so the robot doesn't coast
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // blocker.setPosition(0.35);
        

        // Intake distance sensor (optional)
        DistanceSensor distanceSensor = hardwareMap.tryGet(DistanceSensor.class, DISTANCE_SENSOR_NAME);

        // Prism LEDs (optional): green while the intake sensor holds a ball in range, otherwise the saved Artboard 0
        GoBildaPrismDriver prism = hardwareMap.tryGet(GoBildaPrismDriver.class, PRISM_NAME);

        // Limelight (optional)
        Limelight3A limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        boolean cameraReady = limelight != null;
        if (cameraReady) {
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.start();
        }

        telemetry.addLine("Pinpoint Robot-Relative Drive Ready");
        telemetry.addData("Limelight", cameraReady ? "ready - press X to aim-lock" : "not configured - aim-lock disabled");
        telemetry.update();

        // Pick the alliance's tag range while waiting for Play
        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.b) {
                firstTagId = 30;
                lastTagId = 37;
            } else if (gamepad1.x) {
                firstTagId = 38;
                lastTagId = 45;
            }
            telemetry.addData("Alliance (B = Red, X = Blue)", firstTagId == 30 ? "RED tags 30-37" : "BLUE tags 38-45");
            telemetry.update();
        }

        if (isStopRequested()) return;

        boolean aimOn = false;
        boolean xWasPressed = false;
        boolean bWasPressed = false;
        boolean rbWasPressed = false;
        boolean flowerBarUp = true;
        ShooterState shooterState = ShooterState.OFF;
        ElapsedTime blockerTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();
        double filteredRpm = 0.0;
        double flywheelIntegral = 0.0;
        double shooterRpm = SHOOTER_RPM;
        double distanceRpmAdjust = 0.0;
        double lowBatteryRpmAdjust = 0.0;
        boolean rpmUpWasPressed = false;
        boolean rpmDownWasPressed = false;
        ElapsedTime shooterTimer = new ElapsedTime();
        ElapsedTime brakeTimer = new ElapsedTime();
        double[] lastPowers = new double[4]; // FL, BL, FR, BR
        boolean wasMoving = false;
        boolean fieldCentric = true;
        boolean backWasPressed = false;
        boolean braking = false;
        boolean stickDriveRamping = false;
        ElapsedTime driveRampTimer = new ElapsedTime();
        double[] appliedStick = new double[3]; // y, x, rx actually sent to the mixer
        double[] rampStart = new double[3];
        boolean rumbling = false;
        ElapsedTime ledFullTimer = new ElapsedTime();
        int ledShownMode = 0; // 0 = default artboard, 1 = green, 2 = off (flash gap)
        ElapsedTime ballSeenTimer = new ElapsedTime();

        while (opModeIsActive()) {
            pinpoint.update();

            // Driver controls
            double translateSpeed = gamepad1.a ? SLUG_SPEED : DRIVE_SPEED;
            double stickY = -gamepad1.left_stick_y * translateSpeed;
            double stickX = gamepad1.left_stick_x * translateSpeed;
            double stickRx = gamepad1.right_stick_x * DRIVE_SPEED;
            boolean hasStickInput = Math.abs(stickY) + Math.abs(stickX) + Math.abs(stickRx) > 0.01;
            double[] stickTarget = {stickY, stickX, stickRx};
            if (!hasStickInput) {
                stickDriveRamping = false;
                Arrays.fill(appliedStick, 0.0);
            } else {
                if (!stickDriveRamping) {
                    for (int i = 0; i < 3; i++) {
                        if (accelerationJump(appliedStick[i], stickTarget[i]) > HARMONIC_RAMP_THRESHOLD) {
                            System.arraycopy(appliedStick, 0, rampStart, 0, 3);
                            driveRampTimer.reset();
                            stickDriveRamping = true;
                            break;
                        }
                    }
                }
                if (stickDriveRamping && driveRampTimer.seconds() >= HARMONIC_RAMP_TIME_SEC) {
                    stickDriveRamping = false;
                }
                for (int i = 0; i < 3; i++) {
                    double out = stickTarget[i];
                    if (stickDriveRamping) {
                        double ramped = rampStart[i] + (stickTarget[i] - rampStart[i]) * harmonicRamp(driveRampTimer.seconds());
                        boolean slowing = stickTarget[i] * ramped >= 0 && Math.abs(stickTarget[i]) <= Math.abs(ramped);
                        if (!slowing) {
                            out = ramped;
                        }
                    }
                    appliedStick[i] = out;
                }
            }
            double y = appliedStick[0];
            double x = appliedStick[1];
            double rx = appliedStick[2];

            // Dpad drives inverse robot-relative: up = back, down = forward, left = strafe right, right = strafe left
            if (gamepad1.dpad_up) {
                y = -DRIVE_SPEED;
            } else if (gamepad1.dpad_down) {
                y = DRIVE_SPEED;
            }
            if (gamepad1.dpad_left) {
                x = DRIVE_SPEED;
            } else if (gamepad1.dpad_right) {
                x = -DRIVE_SPEED;
            }

            // Reset field heading
            if (gamepad1.y) {
                pinpoint.resetPosAndIMU();
            }

            // Back button toggles field-centric / robot-relative drive
            boolean backPressed = gamepad1.back;
            if (backPressed && !backWasPressed) {
                fieldCentric = !fieldCentric;
            }
            backWasPressed = backPressed;

            double rotX = x;
            double rotY = y;
            if (fieldCentric) {
                double botHeading = pinpoint.getHeading(AngleUnit.RADIANS);
                rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
                rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
            }

            // Strafing compensation
            rotX *= 1.1;

            // Aim-lock toggle (only on the press, not while held)
            boolean xPressed = gamepad1.x;
            if (xPressed && !xWasPressed && cameraReady) {
                aimOn = !aimOn;
                lockedCell = -1;
                lostTimer.reset();
            }
            xWasPressed = xPressed;

            String aimStatus = cameraReady ? "OFF (press X)" : "no Limelight";
            if (aimOn) {
                if (Math.abs(gamepad1.right_stick_x) > OVERRIDE_DEADBAND) {
                    // Driver override; re-lock on whatever is closest to the crosshair after release
                    lockedCell = -1;
                    aimStatus = "OVERRIDE";
                } else {
                    // Strafe right -> the CELL slides left -> turn left (negative).
                    // rotX is the robot-relative strafe after the field-centric rotation.
                    double strafeTurn = -rotX * STRAFE_TURN_INCHES / Math.max(targetDistance, MIN_DISTANCE_IN);

                    int cell = findTarget(limelight.getLatestResult());
                    if (cell >= 0) {
                        lockedCell = cell;
                        lostTimer.reset();
                        double correction = Math.abs(targetTx) < AIM_DEADBAND ? 0
                                : Range.clip(targetTx * AIM_GAIN, -AIM_MAX_TURN, AIM_MAX_TURN);
                        rx = strafeTurn + correction;
                        aimStatus = String.format("LOCKED cell %d (%.1f deg off, %d/4 tags, %.0f in)",
                                lockedCell, targetTx, targetTagCount, targetDistance);
                    } else if (lockedCell >= 0 && lostTimer.seconds() < LOST_TIMEOUT_SEC) {
                        rx = strafeTurn;
                        aimStatus = "LOCKED (tags blinked out)";
                    } else {
                        aimStatus = "SEARCHING";
                    }
                }
            }

            // Mecanum motor powers
            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1.0);
            double frontLeftPower = ((rotY + rotX + rx) / denominator) * DRIVE_SCALE_FL;
            double backLeftPower = ((rotY - rotX + rx) / denominator) * DRIVE_SCALE_BL;
            double frontRightPower = ((rotY - rotX - rx) / denominator) * DRIVE_SCALE_FR;
            double backRightPower = ((rotY + rotX - rx) / denominator) * DRIVE_SCALE_BR;

            // Short reverse pulse when the sticks are released, to cancel momentum
            boolean hasInput = Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx) > 0.01;
            if (hasInput) {
                wasMoving = true;
                braking = false;
                lastPowers[0] = frontLeftPower;
                lastPowers[1] = backLeftPower;
                lastPowers[2] = frontRightPower;
                lastPowers[3] = backRightPower;
            } else {
                if (wasMoving) {
                    wasMoving = false;
                    braking = true;
                    brakeTimer.reset();
                }
                double speed = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
                if (braking && (brakeTimer.seconds() >= BRAKE_PULSE_SEC || speed < BRAKE_STOPPED_IN_PER_SEC)) {
                    braking = false;
                }
                if (braking) {
                    frontLeftPower = brakePower(lastPowers[0]);
                    backLeftPower = brakePower(lastPowers[1]);
                    frontRightPower = brakePower(lastPowers[2]);
                    backRightPower = brakePower(lastPowers[3]);
                }
            }

            frontLeftMotor.setPower(frontLeftPower);
            backLeftMotor.setPower(backLeftPower);
            frontRightMotor.setPower(frontRightPower);
            backRightMotor.setPower(backRightPower);

            // Stick buttons adjust the shooter rpm (dpad is used for driving here): right = up, left = down
            boolean rpmUp = gamepad1.right_stick_button;
            boolean rpmDown = gamepad1.left_stick_button;
            if (rpmUp && !rpmUpWasPressed) shooterRpm += SHOOTER_RPM_STEP;
            if (rpmDown && !rpmDownWasPressed) shooterRpm -= SHOOTER_RPM_STEP;
            rpmUpWasPressed = rpmUp;
            rpmDownWasPressed = rpmDown;
            shooterRpm = Range.clip(shooterRpm, 0, 6000.0);

            // Distance adjustment is picked before the shot and held while the shot runs
            if (shooterState == ShooterState.OFF || shooterState == ShooterState.SPINNING_UP) {
                distanceRpmAdjust = targetDistance < SHOT_DISTANCE_LOW_IN ? -SHOT_DISTANCE_RPM_ADJUST
                        : targetDistance > SHOT_DISTANCE_HIGH_IN ? SHOT_DISTANCE_RPM_ADJUST : 0.0;
            }
            // Low battery adjustment is picked while idle (voltage sags under load) and held while the shot runs
            if (shooterState == ShooterState.OFF) {
                lowBatteryRpmAdjust = batteryVoltageSensor.getVoltage() < LOW_BATTERY_VOLTS ? LOW_BATTERY_RPM_ADJUST : 0.0;
            }
            double shotRpm = shooterRpm + distanceRpmAdjust + lowBatteryRpmAdjust;

            // Shooter sequence: right bumper click starts it, click again stops it
            boolean rbPressed = gamepad1.right_bumper;
            if (rbPressed && !rbWasPressed) {
                shooterState = shooterState == ShooterState.OFF ? ShooterState.SPINNING_UP : ShooterState.OFF;
                shooterTimer.reset();
                // Aim-lock follows the shooter: on when shooting starts, off when it stops
                if (cameraReady) {
                    aimOn = shooterState != ShooterState.OFF;
                    lockedCell = -1;
                    lostTimer.reset();
                }
                blockerTimer.reset();
            }
            rbWasPressed = rbPressed;
            if (shooterState != ShooterState.OFF && shooterTimer.seconds() >= SHOOTER_AUTO_OFF_SEC) {
                shooterState = ShooterState.OFF;
                if (cameraReady) {
                    aimOn = false;
                    lockedCell = -1;
                }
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
                    && ((flywheelRpm >= shotRpm && flywheelRpm <= shotRpm + SHOOTER_READY_MARGIN_RPM)
                        || blockerTimer.seconds() >= SHOOTER_SPINUP_TIMEOUT_SEC)) {
                shooterState = ShooterState.OPENING_BLOCKER;
                blockerTimer.reset();
            } else if (shooterState == ShooterState.OPENING_BLOCKER && blockerTimer.seconds() >= BLOCKER_OPEN_WAIT_SEC) {
                shooterState = ShooterState.FEEDING;
                blockerTimer.reset();
            } else if (shooterState == ShooterState.FEEDING && blockerTimer.seconds() >= FEED_SEC) {
                shooterState = ShooterState.OFF;
                if (cameraReady) {
                    aimOn = false;
                    lockedCell = -1;
                }
            }

            // Intake: feeds the shooter, otherwise it stays off while the sequence runs
            if (shooterState == ShooterState.FEEDING) {
                intake.setPower(FEED_INTAKE_POWER);
            } else if (shooterState != ShooterState.OFF) {
                intake.setPower(0);
            } else if (gamepad1.left_trigger > 0.1) {
                intake.setPower(-0.25);
            } else if (gamepad1.left_bumper || !flowerBarUp) {
                // Flower bar down runs the intake automatically; the trigger above still overrides it
                intake.setPower(1);
            } else {
                intake.setPower(0);
            }

            // Rumble when a ball has been in range for BALL_SEEN_RUMBLE_SEC while intaking; the intake itself keeps running
            boolean intaking = shooterState == ShooterState.OFF && gamepad1.left_trigger <= 0.1
                    && (gamepad1.left_bumper || !flowerBarUp);

            double distanceIn = Double.NaN;
            if (distanceSensor != null) {
                double reading = distanceSensor.getDistance(DistanceUnit.INCH);
                if (!Double.isNaN(reading)) {
                    distanceIn = Range.clip(reading, 0, DISTANCE_MAX_IN);
                }
            }

            boolean ballInRange = !Double.isNaN(distanceIn) && distanceIn < BALL_RANGE_IN;
            if (!(intaking && ballInRange)) {
                ballSeenTimer.reset();
            }
            boolean shouldRumble = ballSeenTimer.seconds() >= BALL_SEEN_RUMBLE_SEC;
            // Green once the sensor has had something in range for LED_FULL_SEC straight
            if (!ballInRange) ledFullTimer.reset();
            boolean ledFull = ledFullTimer.seconds() >= LED_FULL_SEC;
            // Flash sequence once full: on, off, on, off, then solid green. Not full: the saved default
            int ledMode = 0;
            if (ledFull) {
                int step = (int) ((ledFullTimer.seconds() - LED_FULL_SEC) / LED_FLASH_SEC);
                ledMode = (step < 4 && step % 2 == 1) ? 2 : 1;
            }
            if (prism != null && ledMode != ledShownMode) {
                if (ledMode == 0) {
                    prism.loadAnimationsFromArtboard(Artboard.ARTBOARD_0);
                } else {
                    prism.clearAllAnimations();
                    if (ledMode == 1) {
                        prism.insertAndUpdateAnimation(LayerHeight.LAYER_0, new PrismAnimations.Solid(Color.GREEN));
                    }
                }
                ledShownMode = ledMode;
            }
            if (shouldRumble && !rumbling) {
                gamepad1.rumble(1.0, 1.0, Gamepad.RUMBLE_DURATION_CONTINUOUS);
                rumbling = true;
            } else if (!shouldRumble && rumbling) {
                gamepad1.stopRumble();
                rumbling = false;
            }

            // //Flywheel
            double rpm = 2500.0;
            if (shooterState != ShooterState.OFF) {
                // After the first moments of feeding, raise the target to offset the rpm lost to fast feeding
                double boost = shooterState == ShooterState.FEEDING ? feedBoostRpm(blockerTimer.seconds()) : 0.0;
                double targetRpm = shotRpm + boost;
                double error = targetRpm - flywheelRpm;
                if (Math.abs(error) < FLYWHEEL_INTEGRATE_WINDOW_RPM) {
                    flywheelIntegral = Range.clip(flywheelIntegral + FLYWHEEL_KI * error * dt,
                            -FLYWHEEL_MAX_INTEGRAL, FLYWHEEL_MAX_INTEGRAL);
                }
                double power = FLYWHEEL_KS + FLYWHEEL_KV * targetRpm
                        + FLYWHEEL_KP * error - FLYWHEEL_KD * rpmSlope + flywheelIntegral;
                // Gains are tuned at 12V, so scale for the current battery voltage
                double volts = batteryVoltageSensor.getVoltage();
                double voltageScale = volts > 7.0 ? 12.0 / volts : 1.0;
                flywheel.setPower(Range.clip(power * voltageScale, 0, 1));
            } else if (gamepad1.right_trigger > 0.1) {
                flywheelIntegral = 0;
                flywheel.setPower(-flywheelPower(rpm));
            } else {
                flywheelIntegral = 0;
                flywheel.setPower(0);
            }


            // // Blocker
            boolean blockerOpen = shooterState == ShooterState.OPENING_BLOCKER
                    || shooterState == ShooterState.FEEDING;
            blocker.setPosition(blockerOpen ? BLOCKER_OPEN : BLOCKER_CLOSED);

            // Flower Bar
            boolean bPressed = gamepad1.b;
            if (bPressed && !bWasPressed) {
                flowerBarUp = !flowerBarUp;
            }
            bWasPressed = bPressed;
            flowerBar.setPosition(flowerBarUp ? FLOWER_BAR_UP : FLOWER_BAR_DOWN);
            

            // Telemetry
            telemetry.addData("Aim", aimStatus);
            telemetry.addData("Drive mode (Back to toggle)", fieldCentric ? "FIELD-CENTRIC" : "ROBOT-RELATIVE");
            telemetry.addData("Drive speed", "%s | translate %.2f, turn %.2f", gamepad1.a ? "SLUG" : "normal", translateSpeed, DRIVE_SPEED);
            telemetry.addData("Heading", "%.2f degrees", pinpoint.getHeading(AngleUnit.DEGREES));
            telemetry.addData("Pinpoint X", "%.2f", pinpoint.getPosX(DistanceUnit.INCH));
            telemetry.addData("Pinpoint Y", "%.2f", pinpoint.getPosY(DistanceUnit.INCH));
            telemetry.addData("FL Power", "%.2f", frontLeftPower);
            telemetry.addData("BL Power", "%.2f", backLeftPower);
            telemetry.addData("FR Power", "%.2f", frontRightPower);
            telemetry.addData("BR Power", "%.2f", backRightPower);
            // telemetry.addData("Intake Power", "%.2f", intake.getPower());
            telemetry.addData("Shooter", shooterState);
            telemetry.addData("Flywheel RPM", "%.0f (target %.0f, ready %.0f to %.0f, distance adj %+.0f)", flywheelRpm, shotRpm, shotRpm, shotRpm + SHOOTER_READY_MARGIN_RPM, distanceRpmAdjust);
            telemetry.addData("Flywheel raw", "%.0f ticks/s | power %.2f", flywheelRpm * TICKS_PER_REV / 60.0, flywheel.getPower());
            telemetry.addData("Flower bar", flowerBarUp ? "UP" : "DOWN");
            telemetry.addData("LEDs", ledFull ? "green (ball held)" : "default");
            telemetry.addData("Intake distance", distanceSensor == null ? "not configured" : String.format("%.1f in%s", distanceIn, ballInRange ? " (ball)" : ""));
            telemetry.update();
        }

        gamepad1.stopRumble();
        if (limelight != null) limelight.stop();
    }

    /**
     * Groups visible CELL tags by CELL and picks one to aim at: the locked CELL if visible,
     * otherwise the one closest to straight ahead. Sets targetTx / targetTagCount / targetDistance.
     * Returns the CELL index, or -1 if none.
     */
    private int findTarget(LLResult result) {
        if (result == null || !result.isValid()) return -1;

        double[] txSum = new double[CELL_COUNT];
        int[] count = new int[CELL_COUNT];
        double[] distSum = new double[CELL_COUNT];
        int[] distCount = new int[CELL_COUNT];

        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id < firstTagId || id > lastTagId) continue;
            int cell = (id - firstTagId) / 4;
            txSum[cell] += tag.getTargetXDegrees();
            count[cell]++;
            double dist = distanceInches(tag);
            if (!Double.isNaN(dist)) {
                distSum[cell] += dist;
                distCount[cell]++;
            }
        }

        int best = -1;
        for (int c = 0; c < CELL_COUNT; c++) {
            if (count[c] == 0) continue;
            if (c == lockedCell) { best = c; break; }
            if (best == -1 || Math.abs(txSum[c] / count[c]) < Math.abs(txSum[best] / count[best])) best = c;
        }
        if (best == -1) return -1;

        // Don't jump to a different CELL just because ours flickered out for a moment
        if (lockedCell >= 0 && best != lockedCell && lostTimer.seconds() < LOST_TIMEOUT_SEC) return -1;

        targetTx = txSum[best] / count[best];
        targetTagCount = count[best];
        if (distCount[best] > 0) targetDistance = distSum[best] / distCount[best];
        return best;
    }

    /** Camera-to-tag distance in inches, or NaN if the Limelight isn't giving 3D poses. */
    private static double distanceInches(LLResultTypes.FiducialResult tag) {
        Pose3D pose = tag.getTargetPoseCameraSpace();
        if (pose == null) return Double.NaN;
        Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
        double dist = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
        return dist < 0.1 ? Double.NaN : dist;
    }

    /** How much a command speeds up in the new direction; slowing down toward zero counts as 0, a reversal counts the full swing. */
    private static double accelerationJump(double applied, double target) {
        if (applied * target >= 0) {
            return Math.max(0.0, Math.abs(target) - Math.abs(applied));
        }
        return Math.abs(target - applied);
    }

    /** Fraction of target after elapsedSec: 1 - 0.5^(n+1) for equal-length step n, then 1.0 once the ramp time is up. */
    private static double harmonicRamp(double elapsedSec) {
        if (elapsedSec >= HARMONIC_RAMP_TIME_SEC) {
            return 1.0;
        }
        int step = (int) (elapsedSec / (HARMONIC_RAMP_TIME_SEC / HARMONIC_RAMP_STEPS));
        return 1.0 - Math.pow(0.5, step + 1);
    }

    /** Opposite-direction pulse for one wheel, never stronger than the power it was running at. */
    private static double brakePower(double lastPower) {
        return -Math.signum(lastPower) * Math.min(BRAKE_PULSE_POWER, Math.abs(lastPower));
    }

    /** Feedforward-only flywheel power for a commanded rpm (used for the manual reverse). */
    private static double flywheelPower(double rpm) {
        return Range.clip(FLYWHEEL_KS + FLYWHEEL_KV * rpm, 0, 1);
    }

    public double getTickSpeed(double rpm) {
        return rpm * TICKS_PER_REV / 60.0;
    }
}