package org.firstinspires.ftc.teamcode.pedro.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "New Shooter", group = "Tuning")
public class New_shooter extends LinearOpMode {
    private static final double TICKS_PER_REV = 28.0;
    private static final double START_RPM = 2475.0;
    private static final double RPM_STEP = 100.0;
    private static final double MAX_RPM = 5200.0;

    // Raw ticks read positive on this setup when driven forward, so no sign flip is needed.
    private static final boolean FLYWHEEL_ENCODER_INVERTED = false;

    // Same 12V-normalized gains as the match shooter.
    private static final double KS = 0.139521;
    private static final double KV = 0.00020656;
    private static final double KP = 0.0004974;
    private static final double KD = 0.0000040;
    private static final double KI = 0.0009947;
    private static final double FILTER_TAU_SEC = 0.04;
    private static final double MAX_INTEGRAL = 0.12;
    private static final double INTEGRATE_WINDOW_RPM = 112.5;

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
        flywheel.setDirection(DcMotor.Direction.FORWARD);
        // RUN_USING_ENCODER would engage the hub's velocity loop, which runs to full power on the inverted encoder.
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPower(0);

        double targetRpm = START_RPM;
        double filteredRpm = 0;
        double integral = 0;
        boolean lastUp = false;
        boolean lastDown = false;
        ElapsedTime loopTimer = new ElapsedTime();

        telemetry.addLine("Hold A to run; D-pad up/down adjusts target by 100 RPM.");
        telemetry.update();
        waitForStart();
        loopTimer.reset();

        try {
            while (opModeIsActive()) {
                boolean up = gamepad1.dpad_up;
                boolean down = gamepad1.dpad_down;
                if (up && !lastUp) targetRpm += RPM_STEP;
                if (down && !lastDown) targetRpm -= RPM_STEP;
                targetRpm = Range.clip(targetRpm, 0, MAX_RPM);
                lastUp = up;
                lastDown = down;

                double dt = Math.max(loopTimer.seconds(), 0.004);
                if (dt > 0.5) dt = 0.02;
                loopTimer.reset();
                double rawRpm = flywheel.getVelocity() * (FLYWHEEL_ENCODER_INVERTED ? -1 : 1) * 60.0 / TICKS_PER_REV;
                double previousRpm = filteredRpm;
                filteredRpm += dt / (FILTER_TAU_SEC + dt) * (rawRpm - filteredRpm);
                double rpmSlope = (filteredRpm - previousRpm) / dt;

                if (gamepad1.a && targetRpm > 0) {
                    double error = targetRpm - filteredRpm;
                    if (Math.abs(error) < INTEGRATE_WINDOW_RPM) {
                        integral = Range.clip(integral + KI * error * dt, -MAX_INTEGRAL, MAX_INTEGRAL);
                    }
                    double power = KS + KV * targetRpm + KP * error - KD * rpmSlope + integral;
                    double volts = battery.getVoltage();
                    double voltageScale = volts > 7.0 ? 12.0 / volts : 1.0;
                    flywheel.setPower(Range.clip(power * voltageScale, 0, 1));
                } else {
                    integral = 0;
                    flywheel.setPower(0);
                }

                telemetry.addData("Shooter", gamepad1.a && targetRpm > 0 ? "ON" : "OFF");
                telemetry.addData("Target RPM", "%.0f", targetRpm);
                telemetry.addData("Flywheel RPM", "%.0f", filteredRpm);
                telemetry.addData("Flywheel power", "%.2f", flywheel.getPower());
                telemetry.addData("Raw ticks/sec", "%.2f", flywheel.getVelocity());
                telemetry.update();
            }
        } finally {
            flywheel.setPower(0);
        }
    }
}
