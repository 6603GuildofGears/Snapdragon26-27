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
import static com.pedropathing.ivy.groups.Groups.sequential;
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
    static final double CORNER_INTAKE_PATH_SPEED = 0.4; // fraction of max speed on the path leaving the corner
    static final double CORNER_WAIT_SEC = 0.5; // sit at the corner with the intake running before leaving
    static final double CORNER_SWEEP_DISTANCE_IN = 8; // how far down the wall (in y) the corner sweep goes before coming back
    static final int LIMELIGHT_PIPELINE = 0; // pipeline set up for AprilTags with 3D enabled

    private Follower follower;
    private Shooter shooter;
    private Limelight3A limelight;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(88, 133, 270);
        //good til here
    private final Pose startshoottocornerintake = poseFactory.of(138, 125, 90);
    private final Pose startshoottocornerintakeControl1 = poseFactory.of(119, 79, 0); // control point
    private final Pose cornersweepdown = poseFactory.of(138, 125, 90); // Second pass
    private final Pose cornerintaketoshoot2bridgeStart = poseFactory.of(138, 125, 90);
    private final Pose cornerintaketoshoot2bridge = poseFactory.of(80, 120, 0);
    private final Pose cornerintaketoshoot2bridgeControl1 = poseFactory.of(129, 102, 0);
    private final Pose bridge1toshoot2Start = poseFactory.of(80, 120, 90);
    private final Pose bridge1toshoot2 = poseFactory.of(80, 2, 90);
    private final Pose shoot2toflowerbridgeStart = poseFactory.of(80, 16, 90);
    private final Pose shoot2toflowerbridge = poseFactory.of(80, 24, 270);
    private final Pose bridge2toflower = poseFactory.of(96, 12, 270);
    private final Pose bridge2toflowerControl1 = poseFactory.of(96, 24, 0);
    private final Pose flowertoshoot2birdgeStart = poseFactory.of(92, 12, 270);
    private final Pose flowertoshoot2birdge = poseFactory.of(80, 24, 90);
    private final Pose flowertoshoot2birdgeControl1 = poseFactory.of(92, 24, 0);
    private final Pose bridgetoshoot2afterflower = poseFactory.of(80, 2, 90);
    private final Pose thirdshottopark = poseFactory.of(128, 32, 90);
    private final Pose thirdshottoparkControl1 = poseFactory.of(80, 32, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
            shooter.shoot(),
            // Intake runs from the start of the curve through the corner wait and the slow path to the bridge
            instant(() -> shooter.setIntakePower(INTAKE_POWER)),
            follow(follower, startshoottocornerintake()),
            waitMs(CORNER_WAIT_SEC * 1000),
            follow(follower, cornersweepdown()),
            follow(follower, cornersweepback()),
            follow(follower, cornerintaketoshoot2bridge()),
            instant(() -> shooter.setIntakePower(0)),
            follow(follower, bridge1toshoot2()),
            shooter.shoot(),
            follow(follower, shoot2toflowerbridge()),
            // Intake runs from the start of the curve into the flower
            instant(() -> shooter.setIntakePower(INTAKE_POWER)),
            follow(follower, bridge2toflower()),
            instant(() -> shooter.setIntakePower(0)),
            follow(follower, flowertoshoot2birdge()),
            follow(follower, bridgetoshoot2afterflower()),
            shooter.shoot(),
            follow(follower, thirdshottopark())
        );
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
        return Paths.line(cornersweepdown, startshoottocornerintake).linear(cornersweepdown, startshoottocornerintake)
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
        return Paths.curve(shoot2toflowerbridge, bridge2toflowerControl1, bridge2toflower).constant(bridge2toflower);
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
