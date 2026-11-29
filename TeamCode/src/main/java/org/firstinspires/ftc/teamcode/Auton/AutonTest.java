package org.firstinspires.ftc.teamcode.Auton;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Pedro Auton Test", group = "Autonomous")
public class AutonTest extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.5916, 8.5981, 90);
    private final Pose path1Target = poseFactory.of(7.3581, 97.5997, 180);
    private final Pose path1Control1 = poseFactory.of(32.1536, 16.4665, 0);

    private Path path1;

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);

        // Build path generated from visualizer
        path1 = Paths.curve(start, path1Control1, path1Target).linear(start, path1Target);

        follower.setPose(start);
        follower.update();

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        // Start following path
        follower.follow(path1);

        while (opModeIsActive()) {
            follower.update();

            telemetry.addData("Follower Busy", follower.isBusy());
            telemetry.addData("x", follower.localizer.pose().x());
            telemetry.addData("y", follower.localizer.pose().y());
            telemetry.addData("heading (deg)", Math.toDegrees(follower.localizer.pose().heading()));
            telemetry.update();
        }
    }
}
