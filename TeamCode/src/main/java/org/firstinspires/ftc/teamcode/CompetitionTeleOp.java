package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Flower;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.List;

@Configurable
@TeleOp(
        name = "CompetitionTeleop1",
        group = "TeleOp"
)
public class CompetitionTeleOp extends LinearOpMode {

    // =========================================================
    // SUBSYSTEMS
    // =========================================================

    private Follower follower;

    private Shooter shooter;
    private Intake intake;
    private Transfer transfer;
    private Blocker blocker;
    private Flower flower;
    private boolean flowerUpDown;
    private boolean previousFlowerTrigger;

    // harrison's stuff
    private double intendedHeading = 0;

    @Configurable
    public static class HeadinCorrection {
        public static double p = 0.0;
        public static double i = 0.0;
        public static double d = 0.0;
        public static double thresh = 0.0;
    }

    PIDController pedro;

    private List<LynxModule> hubs;

    // =========================================================
    // RUN OpMODE
    // =========================================================

    @Override
    public void runOpMode() {

        try {

            initialiseRobot();
            showReadyTelemetry();

            waitForStart();

            if (isStopRequested()) {
                return;
            }

            // Shooter spins at firing speed for the whole match
            shooter.shooterOn();

            while (opModeIsActive()) {

                clearBulkCache();

                boolean fire =
                        gamepad1.right_trigger > 0.5;

                boolean intakeRequested =
                        gamepad1.right_bumper;

                boolean reverseRequested =
                        gamepad1.left_bumper;

                boolean shooterOnRequested =
                        gamepad1.cross;

                boolean shooterOffRequested =
                        gamepad1.circle;

                // Toggle the flower only once each time the left trigger is pressed.
                // The trigger must be released before it can toggle again.
                // Use slightly different press/release thresholds to avoid input chatter.
                boolean flowerTriggerPressed = previousFlowerTrigger
                        ? gamepad1.left_trigger > 0.4
                        : gamepad1.left_trigger > 0.6;

                if (flowerTriggerPressed && !previousFlowerTrigger) {
                    flowerUpDown = !flowerUpDown;
                    updateFlower(flowerUpDown);
                }

                previousFlowerTrigger = flowerTriggerPressed;

                updateDrive();

                updateShooterMode(
                        fire,
                        shooterOnRequested,
                        shooterOffRequested
                );

                shooter.update();

                updateIntakeAndBlocker(
                        fire,
                        intakeRequested,
                        reverseRequested
                );

                // Intake only applies motor power in update(),
                // so this must run every loop.
                intake.update();
                transfer.update();


                updateTelemetry(fire);
            }

        } finally {

            safeShutdown();
        }
    }

    // =========================================================
    // INITIALISATION
    // =========================================================

    private void initialiseRobot() {

        follower = Constants.create(hardwareMap);

        this.intendedHeading = follower.pose().heading();
        this.pedro = new PIDController(
                HeadinCorrection.p,
                HeadinCorrection.i,
                HeadinCorrection.d
        );

        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        blocker = new Blocker(hardwareMap);
        flower = new Flower(hardwareMap);

        hubs = hardwareMap.getAll(
                LynxModule.class
        );

        for (LynxModule hub : hubs) {

            hub.setBulkCachingMode(
                    LynxModule.BulkCachingMode.MANUAL
            );
        }

        shooter.shooterOff();

        intake.offMode();
        transfer.offMode();
        intake.update();
        transfer.update();

        blocker.closeBlocker();
        flower.up();
    }

    // =========================================================
    // READY TELEMETRY
    // =========================================================

    private void showReadyTelemetry() {

        telemetry.addLine("ROBOT READY");
        telemetry.addLine();

        telemetry.addLine("Cross / A: Shooter ON (default)");
        telemetry.addLine("Circle / B: Shooter OFF");
        telemetry.addLine("Right Trigger: Fire");
        telemetry.addLine("Right Bumper: Intake");
        telemetry.addLine("Left Bumper: Reverse Intake");
        telemetry.addLine("Left Trigger: Flower");
        telemetry.addLine();

        telemetry.addData(
                "Shoot RPM",
                "%.0f",
                Shooter.SHOOT_RPM
        );

        telemetry.addData(
                "KF / KP",
                "%.7f / %.7f",
                Shooter.KF,
                Shooter.KP
        );

        telemetry.addData(
                "Motor to wheel ratio",
                "%.4f",
                Shooter.MOTOR_TO_WHEEL_RATIO
        );

        telemetry.addData("Heading target", this.intendedHeading);
        telemetry.addData("Heading current", this.follower.pose().heading());
        telemetry.update();
    }

    // =========================================================
    // BULK CACHE
    // =========================================================

    private void clearBulkCache() {

        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }

    // =========================================================
    // DRIVE
    // =========================================================

    private void updateDrive() {

        double current = this.follower.pose().heading();
        double response = this.pedro.calculate(this.intendedHeading, current);

        this.pedro.kP = HeadinCorrection.p;
        this.pedro.kI = HeadinCorrection.i;
        this.pedro.kD = HeadinCorrection.d;

        double forward =
                -gamepad1.left_stick_y;

        double strafe =
                -Math.pow(
                        gamepad1.left_stick_x,
                        1.0
                );

        double turn =
                -Math.pow(
                        gamepad1.right_stick_x,// - response,
                        1.0
                );

        follower.manual(
                new DrivePowers(
                        forward,
                        strafe,
                        turn
                )
        );

        follower.update();
    }

    // =========================================================
    // SHOOTER CONTROL
    // =========================================================

    private void updateShooterMode(
            boolean fire,
            boolean shooterOnRequested,
            boolean shooterOffRequested
    ) {

        if (fire || shooterOnRequested) {

            shooter.shooterOn();

        } else if (shooterOffRequested) {

            shooter.shooterOff();
        }
    }

    // =========================================================
    // INTAKE AND BLOCKER CONTROL
    // =========================================================

    private void updateIntakeAndBlocker(
            boolean fire,
            boolean intakeRequested,
            boolean reverseRequested
    ) {

        if (fire) {

            blocker.openBlocker();
            intake.rapidFireMode();
            transfer.rapidFireMode();

            return;
        }

        blocker.closeBlocker();

        if (intakeRequested) {

            intake.intakeMode();
            transfer.intakeMode();

        } else if (reverseRequested) {

            intake.reverseMode();
            transfer.reverseMode();

        } else {

            intake.offMode();
            transfer.offMode();
        }
    }

    private void updateFlower(
            boolean flowerDownRequested
    ) {

        if (flowerDownRequested) {
            flower.down();
        }
        else {
            flower.up();
        }
    }

    // =========================================================
    // TELEMETRY
    // =========================================================

    private void updateTelemetry(
            boolean fire
    ) {

        telemetry.addData(
                "Shooter Mode",
                shooter.getModeName()
        );

        telemetry.addData(
                "Firing",
                fire ? "YES" : "NO"
        );

        telemetry.addData(
                "Intake",
                "%s | %.2f",
                intake.getModeName(),
                intake.getCommandedPower()
        );

        telemetry.addLine();

        telemetry.addData(
                "Shooter",
                "%.0f / %.0f RPM",
                shooter.getRPM(),
                shooter.getTargetRPM()
        );

        telemetry.addData(
                "Shooter Error",
                "%.0f RPM",
                shooter.getErrorRPM()
        );

        telemetry.addData(
                "Shooter Power",
                "%.3f",
                shooter.getCommandedPower()
        );

        telemetry.addLine();

        telemetry.addData(
                "Battery",
                "%.2f V",
                shooter.getBatteryVoltage()
        );

        telemetry.addData(
                "Voltage Compensation",
                "%.3f",
                shooter.getVoltageCompensation()
        );

        telemetry.addLine();

        telemetry.addData(
                "Shoot RPM",
                "%.0f",
                Shooter.SHOOT_RPM
        );

        telemetry.addData(
                "KF / KP",
                "%.7f / %.7f",
                Shooter.KF,
                Shooter.KP
        );

        telemetry.addData(
                "Wheel Ratio",
                "%.4f",
                Shooter.MOTOR_TO_WHEEL_RATIO
        );

        telemetry.addData(
                "Intake / Rapid",
                "%.2f / %.2f",
                Intake.INTAKE_POWER,
                Intake.RAPID_FIRE_POWER
        );

        telemetry.addData("Heading target", this.intendedHeading);
        telemetry.addData("Heading current", this.follower.pose().heading());

        addPowerLimitWarning();

        telemetry.update();
    }

    // =========================================================
    // POWER LIMIT WARNING
    // =========================================================

    private void addPowerLimitWarning() {

        double safePowerLimit =
                Math.max(
                        0.0,
                        Math.min(
                                1.0,
                                Shooter.MAX_POWER
                        )
                );

        if (shooter.isShooting()
                && safePowerLimit > 0.0
                && shooter.getCommandedPower()
                >= safePowerLimit - 0.001) {

            telemetry.addLine(
                    "WARNING: SHOOTER AT POWER LIMIT"
            );
        }
    }

    // =========================================================
    // SAFE SHUTDOWN
    // =========================================================

    private void safeShutdown() {

        if (intake != null) {

            intake.offMode();
            intake.update();
        }

        if (transfer != null) {
            transfer.offMode();
            transfer.update();
        }

        if (blocker != null) {
            blocker.closeBlocker();
        }

        if (shooter != null) {
            shooter.shooterOff();
        }

        if (flower != null) {
            flower.up();
        }

        if (follower != null) {

            follower.manual(
                    new DrivePowers(
                            0.0,
                            0.0,
                            0.0
                    )
            );

            follower.update();
        }
    }
}