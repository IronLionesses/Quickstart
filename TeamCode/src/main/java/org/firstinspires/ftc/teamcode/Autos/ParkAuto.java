package org.firstinspires.ftc.teamcode.Autos;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;


import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;


import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;



    @Autonomous(name = "CompAuto4")
    public class ParkAuto extends OpMode {

        private Follower follower;
        private Intake intake;
        private Transfer transfer;
        private Shooter shooter;
        private Blocker blocker;

        private ElapsedTime shootTimer = new ElapsedTime();

        private static final PoseFactory poseFactory = PoseFactory.degrees();

        private static final Pose start = poseFactory.of(8.4358, 60.0069, 90);
        private static final Pose parkPose = poseFactory.of(8.7549, 122.5258, 90);

        private static Path goToPark() {
            return line(start, parkPose)
                    .linear(start, parkPose);
        }


        // Shoot the preloaded balls
        Command shoot = Command.build()
                .setStart(() -> {
                    shootTimer.reset();
                    blocker.openBlocker();
                })
                .setExecute(() -> {
                    intake.intakeMode();
                    transfer.intakeMode();
                })
                .setDone(() -> shootTimer.seconds() >= 2.0)
                .setEnd(endCondition -> {
                    intake.offMode();
                    transfer.offMode();
                    blocker.closeBlocker();
                });

        // Main autonomous sequence
        private Command MainAuto() {
            return sequential(
                    waitMs(25000),
                    follow(follower, goToPark()),
                    instant(() -> shooter.shooterOff())
            );
        }

        @Override
        public void init() {

            Scheduler.reset();

            follower = Constants.create(hardwareMap);

            shooter = new Shooter(hardwareMap);
            intake = new Intake(hardwareMap);
            transfer = new Transfer(hardwareMap);

            follower.setPose(start);
            follower.update();
        }

        @Override
        public void start() {
            // Start shooter
            shooter.shooterOn();
            // Schedule autonomous
            schedule( MainAuto());


        }


        @Override
        public void loop() {

            shooter.update();

            follower.update();

            Scheduler.execute();

            intake.update();

            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Heading",
                    Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Follower Mode", follower.mode());

            telemetry.update();
        }

        @Override
        public void stop() {

            if (shooter != null) {
                shooter.shooterOff();
            }

            if (intake != null) {
                intake.offMode();
            }
        }
    }




