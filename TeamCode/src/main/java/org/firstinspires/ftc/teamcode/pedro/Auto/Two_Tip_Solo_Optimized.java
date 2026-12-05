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
import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver.Artboard;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver.LayerHeight;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Shooter;

@Autonomous(name = "Two Tip Solo Optimized", group = "Two Tip")
public class Two_Tip_Solo_Optimized extends LinearOpMode {
    static final double INTAKE_POWER = 1;
    static final double CORNER_WAIT_SEC = 0.25; // sit at the corner with the intake running before leaving
    static final double SWEEP_DISTANCE_IN = 8; // how far down the wall (in y) the corner sweep goes before coming back
    static final double FLOWER_WAIT_SEC = 0.25; // sit at the flower with the intake running
    static final double SHOOT2_RPM_OFFSET = -40; // shoot 2 fires this far off the normal shooter rpm
    static final double STALL_TIMEOUT_SEC = 0.5; // no movement for this long mid-path = skip to the next path
    static final double STALL_MOVE_TOLERANCE_IN = 2; // movement smaller than this counts as not moving
    static final int LIMELIGHT_PIPELINE = 0; // pipeline set up for AprilTags with 3D enabled
    static final double HIVE_TAG_MAX_DISTANCE_IN = 70; // only tags this close count for the hive check (the far tags are ignored)
    static final double HIVE_CHECK_SEC = 0.5; // how long the final shot waits for the close tags to show up before giving up

    // Intake distance sensor + Prism LEDs: sensor in range LED_FULL_SEC straight starts a green flash sequence
    static final String DISTANCE_SENSOR_NAME = "intakeDistance";
    static final String PRISM_NAME = "prism";
    static final double DISTANCE_MAX_IN = 12.0; // out-of-range readings are clipped to this
    static final double BALL_RANGE_IN = 3.5;    // closer than this means a ball is in front of the sensor
    static final double LED_FULL_SEC = 0.5;
    static final double LED_FLASH_SEC = 0.15;   // length of each on / off step: on, off, on, off, then solid green

    private Follower follower;
    private Shooter shooter;
    private Limelight3A limelight;
    private DistanceSensor distanceSensor;
    private GoBildaPrismDriver prism;
    private final ElapsedTime ledFullTimer = new ElapsedTime();
    private int ledShownMode = 0; // 0 = default artboard, 1 = green, 2 = off (flash gap)
    private final ElapsedTime stallTimer = new ElapsedTime();
    private double stallX, stallY;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(88, 133, 270);
    private final Pose startshoottocornerintake = poseFactory.of(138, 125, 90);
    private final Pose startshoottocornerintakeControl1 = poseFactory.of(119, 79, 0); // control point
    private final Pose cornersweepdown = poseFactory.of(130, 125 - SWEEP_DISTANCE_IN, 90);
    private final Pose cornersweepbackControl1 = poseFactory.of(136, 108, 0); // control point
    //finish garden intake, begin driving to shoot
    private final Pose cornerintaketoshoot2Control1 = poseFactory.of(110, 24, 0); // control point

    //this is the shoot pose for the second shot
    private final Pose shoot2 = poseFactory.of(100, 12, 107.5);

    //volley 2 fired, begin moving to flower
    // Flower bar comes down at the start of the path below, heading turns 90 -> 270 along the way
    // Flower intake pauses FLOWER_WAIT_SEC at the flower
    private final Pose shoot2toflower = poseFactory.of(96, 9, 270);
    private final Pose shoot2toflowerControl1 = poseFactory.of(98, 20, 0);
    private final Pose flowerminisweep = poseFactory.of(96, 10 + SWEEP_DISTANCE_IN / 2, 270);

    //3rd shot pose
    private final Pose shoot3 = poseFactory.of(100, 10, 107.5);

    //Intaking from flower #2, after shot 3. Shot 4 is fired from the same pose as shot 3
    private final Pose flower2intakebridge = poseFactory.of(120, 90, 0);
    private final Pose shoot3toflower2bridgeControl1 = poseFactory.of(120, 24, 0); // control point
    private final Pose flower2intake = poseFactory.of(132, 90, 0);
    // Mini sweep in the x direction: intake pose minus half the sweep distance, then back in
    private final Pose flower2minisweep = poseFactory.of(flower2intake.x() - SWEEP_DISTANCE_IN / 2, flower2intake.y(), 0);

    private final Pose thirdshottopark = poseFactory.of(128, 40, 180);
    private final Pose thirdshottoparkControl1 = poseFactory.of(84, 16, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
            shooter.shoot(),
            // Intake runs from the start of the curve through the corner wait and the sweep, then on to the shoot pose
            instant(() -> shooter.setIntakePower(INTAKE_POWER)),
            followOrSkip(startshoottocornerintake()),
            waitMs(CORNER_WAIT_SEC * 1000),
            followOrSkip(cornersweepdown()),
            followOrSkip(cornersweepback()),
            instant(() -> shooter.setRpmOffset(SHOOT2_RPM_OFFSET)),
            instant(shooter::spinUp),
            followOrSkip(cornerintaketoshoot2()),
            instant(() -> shooter.setIntakePower(0)),
            shooter.shoot(),
            instant(() -> shooter.setFlowerBar(true)),
            // Intake runs from the start of the curve into the flower
            instant(() -> shooter.setIntakePower(INTAKE_POWER)),
            followOrSkip(shoot2toflower()),
            waitMs(FLOWER_WAIT_SEC * 1000),
            // Mini sweep: back up half the sweep distance (up in y, since the flower is at the bottom), then back in
            followOrSkip(flowerminisweepup()),
            followOrSkip(flowerminisweepin()),
            //Done with flower
            instant(() -> shooter.setRpmOffset(0)),
            instant(shooter::spinUp),
            followOrSkip(flowertoshoot3()),
            instant(() -> shooter.setFlowerBar(false)),
            instant(() -> shooter.setIntakePower(0)),
            waitMs(1000),
            shooter.shoot(),
            // Flower 2 (same sequence as flower 1, different coordinates): bridge, intake, mini sweep in x, then shot 4
            instant(() -> shooter.setFlowerBar(true)),
            followOrSkip(shoot3toflower2bridge()),
            instant(() -> shooter.setIntakePower(INTAKE_POWER)),
            followOrSkip(flower2bridgetointake()),
            waitMs(FLOWER_WAIT_SEC * 1000),
            followOrSkip(flower2minisweepout()),
            followOrSkip(flower2minisweepin()),
            instant(() -> shooter.setRpmOffset(SHOOT2_RPM_OFFSET)),
            instant(shooter::spinUp),
            followOrSkip(flower2toshoot4()),
            instant(() -> shooter.setFlowerBar(false)),
            instant(() -> shooter.setIntakePower(0)),
            waitMs(1000),
            // Hive check: the close tags only stay visible if the hive hasn't tipped. Give the camera a moment to see them.
            race(waitUntil(this::hiveTagsVisible), waitMs(HIVE_CHECK_SEC * 1000)),
            // Tipped (no close tags): skip the shot and shut the pre-spun shooter off
            conditional(this::hiveTagsVisible, shooter.shoot(), instant(shooter::stop)),
            followOrSkip(thirdshottopark())
        );
    }

    private void updateLeds() {
        if (prism == null || distanceSensor == null) return;
        double reading = distanceSensor.getDistance(DistanceUnit.INCH);
        boolean ballInRange = !Double.isNaN(reading) && Range.clip(reading, 0, DISTANCE_MAX_IN) < BALL_RANGE_IN;
        if (!ballInRange) ledFullTimer.reset();

        // Once full: on, off, on, off, then solid green. Not full: the saved default artboard
        int mode = 0;
        if (ballInRange && ledFullTimer.seconds() >= LED_FULL_SEC) {
            int step = (int) ((ledFullTimer.seconds() - LED_FULL_SEC) / LED_FLASH_SEC);
            mode = (step < 4 && step % 2 == 1) ? 2 : 1;
        }
        if (mode == ledShownMode) return;
        if (mode == 0) {
            prism.loadAnimationsFromArtboard(Artboard.ARTBOARD_0);
        } else {
            prism.clearAllAnimations();
            if (mode == 1) prism.insertAndUpdateAnimation(LayerHeight.LAYER_0, new PrismAnimations.Solid(Color.GREEN));
        }
        ledShownMode = mode;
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
        prism = hardwareMap.tryGet(GoBildaPrismDriver.class, PRISM_NAME);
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

    public Path startshoottocornerintake() {
        return Paths.curve(start, startshoottocornerintakeControl1, startshoottocornerintake).linear(start, startshoottocornerintake);
    }

    public Path cornersweepdown() {
        return Paths.line(startshoottocornerintake, cornersweepdown).linear(startshoottocornerintake, cornersweepdown);
    }

    public Path cornersweepback() {
        return Paths.curve(cornersweepdown, cornersweepbackControl1, startshoottocornerintake).linear(cornersweepdown, startshoottocornerintake);
    }

    public Path cornerintaketoshoot2() {
        return Paths.curve(startshoottocornerintake, cornerintaketoshoot2Control1, shoot2).linear(startshoottocornerintake, shoot2);
    }

    public Path shoot2toflower() {
        return Paths.line(shoot2, shoot2toflower).constant(shoot2toflower);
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

    public Path shoot3toflower2bridge() {
        return Paths.curve(shoot3, shoot3toflower2bridgeControl1, flower2intakebridge).linear(shoot3, flower2intakebridge);
    }

    public Path flower2bridgetointake() {
        return Paths.line(flower2intakebridge, flower2intake).constant(flower2intake);
    }

    public Path flower2minisweepout() {
        return Paths.line(flower2intake, flower2minisweep).constant(flower2minisweep);
    }

    public Path flower2minisweepin() {
        return Paths.line(flower2minisweep, flower2intake).constant(flower2intake);
    }

    public Path flower2toshoot4() {
        return Paths.line(flower2intake, shoot3).linear(flower2intake, shoot3);
    }

    public Path thirdshottopark() {
        return Paths.curve(shoot3, thirdshottoparkControl1, thirdshottopark).constant(thirdshottopark);
    }
}
