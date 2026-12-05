package org.firstinspires.ftc.teamcode.pedro.Auto;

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
import com.qualcomm.robotcore.util.ElapsedTime;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.pedro.ShotLeds;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Shooter;

@Autonomous(name = "Three Tip Secondary 25656", group = "Three Tip")
public class Three_Tip_Secondary_25656 extends LinearOpMode {
    static final double INTAKE_POWER = 1;
    static final double SWEEP_DISTANCE_IN = 8; // how far the flower mini sweep goes before coming back
    static final double FLOWER_WAIT_SEC = 0.25; // sit at the flower with the intake running
    static final double SHOOT2_RPM_OFFSET = -40; // shoot 2 fires this far off the normal shooter rpm
    static final double STALL_TIMEOUT_SEC = 0.5; // no movement for this long mid-path = skip to the next path
    static final double STALL_MOVE_TOLERANCE_IN = 2; // movement smaller than this counts as not moving
    static final int LIMELIGHT_PIPELINE = 0; // pipeline set up for AprilTags with 3D enabled
    static final double HIVE_TAG_MAX_DISTANCE_IN = 70; // only tags this close count for the hive check (the far tags are ignored)
    static final double HIVE_SEEN_SEC = 1.0; // close tags must stay visible this long before the first shot fires
    static final double TAG_WAIT_TIMEOUT_SEC = 25.0; // auto time after which we stop waiting for the tags and just flower + park

    // Intake distance sensor + Prism LEDs (see ShotLeds for the red shot snake and the green ball-held sequence)
    static final String DISTANCE_SENSOR_NAME = "intakeDistance";
    static final String PRISM_NAME = "prism";
    static final double DISTANCE_MAX_IN = 12.0; // out-of-range readings are clipped to this
    static final double BALL_RANGE_IN = 3.5;    // closer than this means a ball is in front of the sensor

    private Follower follower;
    private Shooter shooter;
    private Limelight3A limelight;
    private DistanceSensor distanceSensor;
    private ShotLeds leds;
    private final ElapsedTime stallTimer = new ElapsedTime();
    private final ElapsedTime tagSeenTimer = new ElapsedTime();
    private final ElapsedTime autoTimer = new ElapsedTime(); // runs from the start of the auto
    private boolean tagsConfirmed;
    private double stallX, stallY;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(88,8, 90);

    //volley 2 fired, begin moving to flower
    // Flower bar comes down at the start of the path below, heading turns 90 -> 270 along the way
    // Flower intake pauses FLOWER_WAIT_SEC at the flower
    private final Pose shoot2toflower = poseFactory.of(96, 9, 270);
    private final Pose shoot2toflowerControl1 = poseFactory.of(104, 20, 0);
    private final Pose flowerminisweep = poseFactory.of(96, 10 + SWEEP_DISTANCE_IN / 2, 270);

    //3rd shot pose
    private final Pose shoot3 = poseFactory.of(100, 10, 107.5);

    private final Pose thirdshottopark = poseFactory.of(128, 28, 180);
    private final Pose thirdshottoparkControl1 = poseFactory.of(84, 16, 0);

    // Autonomous routine: wait for the hive tags, then shoot from the wall, intake one flower, shoot from the third shot
    // spot with the lowered rpm, park. If the tags never show up by TAG_WAIT_TIMEOUT_SEC, skip the shots: flower, then park.
    public Command autoRoutine() {
        return sequential(
            instant(() -> shooter.setRpmOffset(0)),
            instant(tagSeenTimer::reset),
            race(waitUntil(this::hiveTagsSeenLongEnough), waitUntil(() -> autoTimer.seconds() >= TAG_WAIT_TIMEOUT_SEC)),
            conditional(() -> tagsConfirmed, fullRoutine(), flowerAndParkRoutine())
        );
    }

    private Command fullRoutine() {
        return sequential(
            shooter.shoot(),
            // Flower bar comes down and the intake runs from the start of the curve into the flower
            instant(() -> shooter.setFlowerBar(true)),
            instant(() -> shooter.setIntakePower(INTAKE_POWER)),
            followOrSkip(starttoflower()),
            waitMs(FLOWER_WAIT_SEC * 1000),
            // Mini sweep: back up half the sweep distance (up in y, since the flower is at the bottom), then back in
            followOrSkip(flowerminisweepup()),
            followOrSkip(flowerminisweepin()),
            // Done with flower: lowered rpm, spin up on the way to the shoot pose
            instant(() -> shooter.setRpmOffset(SHOOT2_RPM_OFFSET)),
            instant(shooter::spinUp),
            followOrSkip(flowertoshoot3()),
            instant(() -> shooter.setFlowerBar(false)),
            instant(() -> shooter.setIntakePower(0)),
            waitMs(1000),
            shooter.shoot(),
            followOrSkip(thirdshottopark())
        );
    }

    /** Tags never confirmed in time: no shots, just the flower intake and then park. */
    private Command flowerAndParkRoutine() {
        return sequential(
            instant(shooter::stop), // stop the shooter if it was revving for the shot
            instant(() -> shooter.setFlowerBar(true)),
            instant(() -> shooter.setIntakePower(INTAKE_POWER)),
            followOrSkip(starttoflower()),
            waitMs(FLOWER_WAIT_SEC * 1000),
            instant(() -> shooter.setFlowerBar(false)),
            instant(() -> shooter.setIntakePower(0)),
            followOrSkip(flowertopark())
        );
    }

    /** Revs the shooter while the close tags are visible; true once they've been visible without a gap for HIVE_SEEN_SEC. */
    private boolean hiveTagsSeenLongEnough() {
        if (hiveTagsVisible()) {
            shooter.spinUp();
        } else {
            tagSeenTimer.reset();
        }
        tagsConfirmed = tagSeenTimer.seconds() >= HIVE_SEEN_SEC;
        return tagsConfirmed;
    }

    private void updateLeds() {
        boolean ballInRange = false;
        if (distanceSensor != null) {
            double reading = distanceSensor.getDistance(DistanceUnit.INCH);
            ballInRange = !Double.isNaN(reading) && Range.clip(reading, 0, DISTANCE_MAX_IN) < BALL_RANGE_IN;
        }
        leds.update(shooter.isSpinningUp(), shooter.getSpinProgress(), shooter.isFeeding(), ballInRange);
    }

    /** True if the Limelight currently sees an AprilTag with a valid 3D pose within HIVE_TAG_MAX_DISTANCE_IN (ignores the far tags). */
    private boolean hiveTagsVisible() {
        if (limelight == null) return true; // no camera: assume the hive is fine and shoot like normal
        LLResult result = limelight.getLatestResult();
        if (result == null) return false;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null) continue;
            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            double dist = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (dist >= 0.1 && dist <= HIVE_TAG_MAX_DISTANCE_IN) return true; // dist ~0 = 3D not enabled on the pipeline
        }
        return false;
    }

    /** Follows the path, but moves on if the robot hasn't moved for STALL_TIMEOUT_SEC. */
    private Command followOrSkip(Path path) {
        return sequential(
            instant(this::resetStall),
            race(follow(follower, path), waitUntil(() -> stallTimer.seconds() >= STALL_TIMEOUT_SEC))
        );
    }

    private void resetStall() {
        stallX = follower.pose().x();
        stallY = follower.pose().y();
        stallTimer.reset();
    }

    private void updateStall() {
        double dx = follower.pose().x() - stallX;
        double dy = follower.pose().y() - stallY;
        if (Math.hypot(dx, dy) > STALL_MOVE_TOLERANCE_IN) resetStall();
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        shooter = new Shooter(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        distanceSensor = hardwareMap.tryGet(DistanceSensor.class, DISTANCE_SENSOR_NAME);
        leds = new ShotLeds(hardwareMap.tryGet(GoBildaPrismDriver.class, PRISM_NAME));
        if (limelight != null) {
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.start();
        }

        // Live tag check from the start pose: reposition the robot until the tags show as visible
        while (!isStarted() && !isStopRequested()) {
            addTagTelemetry();
            telemetry.update();
        }
        if (isStopRequested()) {
            if (limelight != null) limelight.stop();
            return;
        }

        autoTimer.reset();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            shooter.update();
            updateStall();
            updateLeds();
            Scheduler.execute();

            addTagTelemetry();
            telemetry.addData("Shooter RPM", "%.0f", shooter.getRpm());
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        shooter.stop();
        if (limelight != null) limelight.stop();
    }

    /** Shows whether the Limelight sees any AprilTag, which IDs, and the nearest tag's distance. */
    private void addTagTelemetry() {
        if (limelight == null) {
            telemetry.addData("Tags", "NO LIMELIGHT in the hardware config (named \"limelight\")");
            return;
        }

        LLResult result = limelight.getLatestResult();
        StringBuilder ids = new StringBuilder();
        double nearest = Double.NaN;
        if (result != null) {
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                ids.append(tag.getFiducialId()).append(' ');
                Pose3D pose = tag.getTargetPoseCameraSpace();
                if (pose == null) continue;
                Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
                double dist = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
                if (dist < 0.1) continue; // all-zero pose = 3D not enabled on the pipeline
                if (Double.isNaN(nearest) || dist < nearest) nearest = dist;
            }
        }

        if (ids.length() == 0) {
            telemetry.addData("Tags", "NOT VISIBLE from here - move the robot and watch this line");
        } else if (Double.isNaN(nearest)) {
            telemetry.addData("Tags", "SEEN [" + ids.toString().trim() + "] but no 3D distance (enable 3D on the pipeline)");
        } else {
            telemetry.addData("Tags", String.format("VISIBLE [%s] nearest %.1f in",
                    ids.toString().trim(), nearest));
        }
        telemetry.addData("Limelight", "connected=%b running=%b | last update %d ms ago",
                limelight.isConnected(), limelight.isRunning(), limelight.getTimeSinceLastUpdate());
    }

    public Path starttoflower() {
        return Paths.curve(start, shoot2toflowerControl1, shoot2toflower).constant(shoot2toflower);
    }

    public Path flowerminisweepup() {
        return Paths.line(shoot2toflower, flowerminisweep).constant(flowerminisweep);
    }

    public Path flowerminisweepin() {
        return Paths.line(flowerminisweep, shoot2toflower).constant(shoot2toflower);
    }

    public Path flowertoshoot3() {
        return Paths.line(shoot2toflower, shoot3).linear(shoot2toflower, shoot3);
    }

    public Path flowertopark() {
        return Paths.curve(shoot2toflower, thirdshottoparkControl1, thirdshottopark).constant(thirdshottopark);
    }

    public Path thirdshottopark() {
        return Paths.curve(shoot3, thirdshottoparkControl1, thirdshottopark).constant(thirdshottopark);
    }
}
