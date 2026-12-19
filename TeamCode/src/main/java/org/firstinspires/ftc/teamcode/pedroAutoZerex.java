package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Blue Auto", group = "Autonomous")
public class pedroAutoZerex extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(56, 20, 90);
    private final Pose penStroke = poseFactory.of(10.3343, 98.891, 106.5276);
    private final Pose penStrokeThrough1 = poseFactory.of(31.5814, 46.039, 0);
    Intake intake;
    Transfer transfer;
    Outtake shooter;

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                waitMs(500),
                instant(()->shooter.shoot(-2400)),
                waitMs(2000),
                parallel(
                        instant(() -> intake.intake()),
                        instant(()->transfer.transfer())),
                waitMs(100),
                instant(()->intake.stop()),
                instant(()->transfer.stop()),
                waitMs(1500),
                parallel(
                        instant(() -> intake.intake()),
                        instant(()->transfer.transfer())),
                waitMs(100),
                instant(()->intake.stop()),
                instant(()->transfer.stop()),
                waitMs(1500),
                parallel(
                        instant(() -> intake.intake()),
                        instant(()->transfer.transfer())),
                waitMs(100),
                instant(()->intake.stop()),
                instant(()->transfer.stop()),
                waitMs(1500),
                parallel(
                        instant(() -> intake.intake()),
                        instant(()->transfer.transfer())),
                waitMs(100),
                instant(()->shooter.stop()),
                instant(()->intake.stop()),
                instant(()->transfer.stop()),
                waitMs(500),
                follow(follower, penStroke())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        DcMotorEx Shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        DcMotor Transfer = hardwareMap.dcMotor.get("transfer");
        DcMotor Intake = hardwareMap.dcMotor.get("intake");
        shooter = new Outtake(Shooter);
        transfer = new Transfer(Transfer);
        intake= new Intake(Intake);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path penStroke() {
        return Paths.through(path1, penStrokeThrough1, penStroke).tangent();
    }
}
