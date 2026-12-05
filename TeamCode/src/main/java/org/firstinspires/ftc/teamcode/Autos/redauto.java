
package org.firstinspires.ftc.teamcode.Autos;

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
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "CompAuto")
public class redauto extends OpMode {

    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private Flower flower;
    private Blocker blocker;

    private ElapsedTime shootTimer = new ElapsedTime();
    private ElapsedTime intakeTimer = new ElapsedTime();
    private ElapsedTime flowerTimer = new ElapsedTime();

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    private static final Pose start = poseFactory.of(54.684690512253425, 9.339638157894738, 270);
    private static final Pose cornerIntake = poseFactory.of(9.35, 9.2, 270);
    private static final Pose moveBackFromCorner = poseFactory.of(9.35, 10.4, 270);
    private static final Pose cornerIntakeAgain = poseFactory.of(9.35, 9.2, 270);
    private static final Pose controlPoint1 = poseFactory.of(11.23, 34.48, 270);
    private static final Pose underTheGoal = poseFactory.of(60.18, 42.09, 90);
    private static final Pose northShootingPosition = poseFactory.of(49, 127.1863, 90);
    private static final Pose awayFromFlower = poseFactory.of(52.86, 113.33, 90);
    private static final Pose flowerIntakeSpot = poseFactory.of(45.94, 126.59, 90);
    private static final Pose controlPoint2 = poseFactory.of(57.59, 100.56, 90);
    private static final Pose park = poseFactory.of(10.31, 123.57, 0);

    private static Path intakeFromCorner(){
        return curve(start, controlPoint1, cornerIntake)
                .linear(start, cornerIntake);
    }
    private static Path backFromCorner() {
        return line(cornerIntake, moveBackFromCorner)
                .linear(cornerIntake, moveBackFromCorner);

    }
    private static Path goBackToCorner(){
        return line(moveBackFromCorner, cornerIntakeAgain)
                .linear(moveBackFromCorner,cornerIntakeAgain);
    }
    private static Path goToUnderGoal(){
        return line(cornerIntakeAgain, underTheGoal)
                .linear(cornerIntakeAgain, underTheGoal);
    }

    private static Path goToNorthShootingPosition(){
        return line(underTheGoal, northShootingPosition)
        .linear(underTheGoal, northShootingPosition);
    }
    private static Path goBackToIntakeFlower(){
        return line(northShootingPosition, awayFromFlower)
                .linear(northShootingPosition, awayFromFlower);
    }
    private static Path intakeFlower(){
        return line(awayFromFlower, flowerIntakeSpot)
                .linear(awayFromFlower, flowerIntakeSpot);
    }

    private static Path goBackAfterIntakingFlower() {
        return line(flowerIntakeSpot, awayFromFlower)
                .linear(flowerIntakeSpot, awayFromFlower);
    }

    private static Path goToShootFlowerBalls() {
        return line(awayFromFlower, northShootingPosition)
                .linear(awayFromFlower, northShootingPosition);
    }
    private static Path goToPark(){
        return curve(northShootingPosition, controlPoint2, park)
                .linear(northShootingPosition, park);
    }

    Command shoot = Command.build()
            .setStart(() -> {
                shootTimer.reset();
                blocker.openBlocker();
            })
            .setExecute(() -> {
                intake.intakeMode();
                transfer.intakeMode();
            })
            .setDone(() -> shootTimer.seconds() >= 3.0)
            .setEnd(endCondition -> {
                intake.offMode();
                transfer.offMode();
                blocker.closeBlocker();
            });

    Command intakeFor2Seconds = Command.build()
            .setStart(() -> {
                intakeTimer.reset();
            })
            .setExecute(() -> {
                intake.intakeMode();
                transfer.intakeMode();
            })
            .setDone(() -> intakeTimer.seconds() >= 2.5)
            .setEnd(endCondition -> {
                intake.offMode();
                transfer.offMode();
            });

    Command deadlineIntakeCommand = Command.build()
            .setExecute(() -> {
                intake.intakeMode();
                transfer.intakeMode();
                    })
            .setEnd(endCondition -> {
                intake.offMode();
                transfer.offMode();
            });
    Command flowerDown = Command.build()
            .setStart(() -> {
                flowerTimer.reset();
                flower.down();
            })
            .setDone(() -> flowerTimer.seconds() >= 1.0)
            .setEnd(endCondition -> {
                flower.down();
            });

    Command flowerUp = Command.build()
            .setStart(() -> {
                flowerTimer.reset();
                flower.up();
            })
            .setDone(() -> flowerTimer.seconds() >= 1.0)
            .setEnd(endCondition -> {
                flower.up();
            });


    // Main autonomous sequence
    private Command mainAuto() {
        return sequential(
                waitMs(3000),
                shoot,
              //   deadline(
                     follow(follower, intakeFromCorner()),
                   //   deadlineIntakeCommand),
                intakeFor2Seconds,
                follow(follower, backFromCorner()),
                follow(follower, goBackToCorner()),
                intakeFor2Seconds,
                follow(follower, goToUnderGoal()),
                follow(follower, goToNorthShootingPosition()),
                waitMs(300),
                shoot,
                follow(follower, goBackToIntakeFlower()),
                flowerDown,
                follow(follower, intakeFlower()),
                intakeFor2Seconds,
                follow(follower, goBackAfterIntakingFlower()),
                flowerUp,
                follow(follower, goToShootFlowerBalls()),
                shoot,
                waitMs(300),
                follow(follower, goToPark())
                );
    }

    @Override
    public void init() {

        Scheduler.reset();

        follower = Constants.create(hardwareMap);

        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        flower = new Flower(hardwareMap);
        blocker = new Blocker(hardwareMap);

        follower.setPose(start);
        follower.update();
    }

    @Override
    public void start() {
        shooter.shooterOn();

        // Schedule autonomous
        schedule(mainAuto());
    }

    @Override
    public void loop() {

        shooter.update();
        follower.update();
        Scheduler.execute();

        intake.update();
        transfer.update();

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

        if (transfer != null) {
            transfer.offMode();
        }
    }
}
