package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Configurable
public class Transfer {

    public static double TRANSFER_POWER = 0.25;
    public static double RAPID_FIRE_POWER = 0.4;
    public static double REVERSE_POWER = -1.0;

    public enum Mode {
        OFF,
        INTAKE,
        REVERSE,
        RAPID_FIRE
    }

    private final DcMotor transferMotor;

    private Mode mode = Mode.OFF;
    private double commandedPower = 0.0;

    // Last power actually sent to the motors, so we only
    // write to the hub when the value changes.
    private double appliedPower = Double.NaN;

    public Transfer(HardwareMap hardwareMap) {
        transferMotor = hardwareMap.get(DcMotor.class, "intakeMotor1");
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Uncomment/adjust if the motors are mounted opposite each other
        // intakeMotor.setDirection(DcMotor.Direction.REVERSE);

        offMode();
        update();
    }

    public void offMode()       { mode = Mode.OFF; }
    public void intakeMode()    { mode = Mode.INTAKE; }
    public void reverseMode()   { mode = Mode.REVERSE; }
    public void rapidFireMode() { mode = Mode.RAPID_FIRE; }

    public void update() {
        switch (mode) {
            case INTAKE:     commandedPower = TRANSFER_POWER; break;
            case REVERSE:    commandedPower = REVERSE_POWER; break;
            case RAPID_FIRE: commandedPower = RAPID_FIRE_POWER; break;
            default:         commandedPower = 0.0; break;
        }

        if (commandedPower != appliedPower) {
            transferMotor.setPower(commandedPower);
            appliedPower = commandedPower;
        }
    }

    public Mode getMode() { return mode; }
    public String getModeName() { return mode.name(); }
    public double getCommandedPower() { return commandedPower; }
}