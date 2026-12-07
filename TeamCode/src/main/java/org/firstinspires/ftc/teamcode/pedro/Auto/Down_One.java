package org.firstinspires.ftc.teamcode.pedro.Auto;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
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
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.pedro.Shooter;

@Autonomous(name = "Single Tip, Then Park", group = "One Tip")
public class Down_One extends LinearOpMode {
    static final int LIMELIGHT_PIPELINE = 0;
    static final double HIVE_TAG_MAX_DISTANCE_IN = 70;
    static final double TAG_WAIT_TIMEOUT_SEC = 25.0;

    private Follower follower;
    private Shooter shooter;
    private Limelight3A limelight;
    private final ElapsedTime autoTimer = new ElapsedTime();
    private boolean tagsConfirmed;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(79, 8, 90);
    private final Pose path1 = poseFactory.of(132, 26, 180);
    private final Pose path1Control1 = poseFactory.of(85.5216, 24.5635, 0);

    // Shoot when a close tag is visible, or skip the shot at the timeout.
    public Command autoRoutine() {
        return sequential(
            waitUntil(this::tagSeenOrTimedOut),
            conditional(() -> tagsConfirmed, shooter.shoot(), instant(shooter::stop)),
            follow(follower, path1())
        );
    }

    private boolean tagSeenOrTimedOut() {
        if (autoTimer.seconds() >= TAG_WAIT_TIMEOUT_SEC) return true;
        tagsConfirmed = hiveTagsVisible();
        return tagsConfirmed;
    }

    private boolean hiveTagsVisible() {
        if (limelight == null) return false;
        LLResult result = limelight.getLatestResult();
        if (result == null) return false;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            Pose3D pose = tag.getTargetPoseCameraSpace();
            if (pose == null) continue;
            Position p = pose.getPosition().toUnit(DistanceUnit.INCH);
            double distance = Math.sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (distance >= 0.1 && distance <= HIVE_TAG_MAX_DISTANCE_IN) return true;
        }
        return false;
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
        } else {
            telemetry.addData("Limelight", "Not found; will park without shooting");
            telemetry.update();
        }

        waitForStart();
        if (isStopRequested()) {
            if (limelight != null) limelight.stop();
            return;
        }

        autoTimer.reset();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            shooter.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Hive tag", limelight == null ? "No Limelight" :
                    tagsConfirmed ? "Confirmed" :
                    autoTimer.seconds() >= TAG_WAIT_TIMEOUT_SEC ? "Timed out" : "Waiting");
            telemetry.addData("Auto time", "%.1f", autoTimer.seconds());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        shooter.stop();
        if (limelight != null) limelight.stop();
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }
}
