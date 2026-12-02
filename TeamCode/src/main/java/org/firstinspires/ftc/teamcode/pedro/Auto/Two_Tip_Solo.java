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
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Shooter;

@Autonomous(name = "Two_Tip_Solo", group = "Autonomous")
public class Two_Tip_Solo extends LinearOpMode {
    static final double INTAKE_POWER = 1;
    static final double CORNER_INTAKE_PATH_SPEED = 0.75; // fraction of max speed on the path leaving the corner
    static final double CORNER_WAIT_SEC = 0.5; // sit at the corner with the intake running before leaving
    static final double SWEEP_DISTANCE_IN = 8; // how far down the wall (in y) the corner sweep goes before coming back
    static final double FLOWER_PATH_SPEED = 0.4; // fraction of max speed on the flower paths
    static final double FLOWER_WAIT_SEC = 2; // sit at the flower with the intake running
    static final double FLOWER_SWEEP_DISTANCE_IN = 2; // how far the flower sweep jerks to the side (in x)
    static final double STALL_TIMEOUT_SEC = 2; // no movement for this long mid-path = skip to the next path
    static final double STALL_MOVE_TOLERANCE_IN = 2; // movement smaller than this counts as not moving
    static final int LIMELIGHT_PIPELINE = 0; // pipeline set up for AprilTags with 3D enabled

    private Follower follower;
    private Shooter shooter;
    private Limelight3A limelight;
    private final ElapsedTime stallTimer = new ElapsedTime();
    private double stallX, stallY;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(88, 133, 270);
        //good til here
    private final Pose startshoottocornerintake = poseFactory.of(138, 124.5, 90);
    private final Pose startshoottocornerintakeControl1 = poseFactory.of(119, 79, 0); // control point
    private final Pose cornersweepdown = poseFactory.of(132, 125 - SWEEP_DISTANCE_IN, 90);
    //finish garden intake, begin driving to shoot
    private final Pose cornerintaketoshoot2bridgeStart = poseFactory.of(137, 123.5, 90);
    private final Pose cornerintaketoshoot2bridge = poseFactory.of(84, 120, 0);
    private final Pose cornerintaketoshoot2bridgeControl1 = poseFactory.of(129, 102, 0);
    private final Pose bridge1toshoot2Start = poseFactory.of(82, 120, 90);
    private final Pose bridge1toshoot2 = poseFactory.of(82, 2, 90);
    //volley 2 fired
    private final Pose shoot2toflowerbridgeStart = poseFactory.of(82, 16, 90);
    private final Pose shoot2toflowerbridge = poseFactory.of(82, 28, 270);
    // Flower bar comes down at the start of the path above
    // Flower intake runs at FLOWER_PATH_SPEED and pauses FLOWER_WAIT_SEC at the flower
    private final Pose bridge2toflower = poseFactory.of(96, 14, 270);
    private final Pose bridge2toflowerControl1 = poseFactory.of(98, 28, 0);
    // Flower sweep jerks sideways in x (one direction only), then returns to the next path's start
    private final Pose flowersweep = poseFactory.of(96 + FLOWER_SWEEP_DISTANCE_IN, 14, 270);

    private final Pose flowertoshoot2birdgeStart = poseFactory.of(92, 12, 270);
    private final Pose flowertoshoot2birdge = poseFactory.of(82, 28, 90);
    private final Pose flowertoshoot2birdgeControl1 = poseFactory.of(92, 28, 0);

    private final Pose bridgetoshoot2afterflower = poseFactory.of(82, 2, 90);
    private final Pose thirdshottopark = poseFactory.of(128, 32, 90);
    private final Pose thirdshottoparkControl1 = poseFactory.of(84, 32, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
            shooter.shoot(),
            // Intake runs from the start of the curve through the corner wait and the slow path to the bridge
            instant(() -> shooter.setIntakePower(INTAKE_POWER)),
            followOrSkip(startshoottocornerintake()),
            waitMs(CORNER_WAIT_SEC * 1000),
            followOrSkip(cornersweepdown()),
            followOrSkip(cornersweepback()),
            followOrSkip(cornerintaketoshoot2bridge()),
            instant(() -> shooter.setIntakePower(0)),
            followOrSkip(bridge1toshoot2()),
            shooter.shoot(),
            instant(() -> shooter.setFlowerBar(true)),
            followOrSkip(shoot2toflowerbridge()),
            // Intake runs from the start of the curve into the flower, then sweeps and returns to the next path's start
            instant(() -> shooter.setIntakePower(INTAKE_POWER)),
            followOrSkip(bridge2toflower()),
            waitMs(FLOWER_WAIT_SEC * 1000),
            followOrSkip(flowersweepout()),
            followOrSkip(flowersweepback()),
            instant(() -> shooter.setIntakePower(0)),
            instant(() -> shooter.setFlowerBar(false)),
            followOrSkip(flowertoshoot2birdge()),
            followOrSkip(bridgetoshoot2afterflower()),
            shooter.shoot(),
            followOrSkip(thirdshottopark())
        );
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
            Scheduler.execute();

            addTagTelemetry();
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
        return Paths.line(startshoottocornerintake, cornersweepdown).linear(startshoottocornerintake, cornersweepdown)
                .with(Constants.foresightConfig.maxPathSpeed.at(CORNER_INTAKE_PATH_SPEED));
    }

    public Path cornersweepback() {
        return Paths.line(cornersweepdown, cornerintaketoshoot2bridgeStart).linear(cornersweepdown, cornerintaketoshoot2bridgeStart)
                .with(Constants.foresightConfig.maxPathSpeed.at(CORNER_INTAKE_PATH_SPEED));
    }

    public Path cornerintaketoshoot2bridge() {
        return Paths.curve(cornerintaketoshoot2bridgeStart, cornerintaketoshoot2bridgeControl1, cornerintaketoshoot2bridge).linear(cornerintaketoshoot2bridgeStart, cornerintaketoshoot2bridge)
                .with(Constants.foresightConfig.maxPathSpeed.at(CORNER_INTAKE_PATH_SPEED));
    }

    public Path bridge1toshoot2() {
        return Paths.line(bridge1toshoot2Start, bridge1toshoot2).linear(bridge1toshoot2Start, bridge1toshoot2);
    }

    public Path shoot2toflowerbridge() {
        return Paths.line(shoot2toflowerbridgeStart, shoot2toflowerbridge).linear(shoot2toflowerbridgeStart, shoot2toflowerbridge);
    }

    public Path bridge2toflower() {
        return Paths.curve(shoot2toflowerbridge, bridge2toflowerControl1, bridge2toflower).constant(bridge2toflower)
                .with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_PATH_SPEED));
    }

    public Path flowersweepout() {
        return Paths.line(bridge2toflower, flowersweep).constant(flowersweep)
                .with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_PATH_SPEED));
    }

    public Path flowersweepback() {
        return Paths.line(flowersweep, flowertoshoot2birdgeStart).constant(flowertoshoot2birdgeStart)
                .with(Constants.foresightConfig.maxPathSpeed.at(FLOWER_PATH_SPEED));
    }

    public Path flowertoshoot2birdge() {
        return Paths.curve(flowertoshoot2birdgeStart, flowertoshoot2birdgeControl1, flowertoshoot2birdge).linear(flowertoshoot2birdgeStart, flowertoshoot2birdge);
    }

    public Path bridgetoshoot2afterflower() {
        return Paths.line(flowertoshoot2birdge, bridgetoshoot2afterflower).constant(bridgetoshoot2afterflower);
    }

    public Path thirdshottopark() {
        return Paths.curve(bridgetoshoot2afterflower, thirdshottoparkControl1, thirdshottopark).constant(thirdshottopark);
    }
}
