package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.Set;

/**
 * Drive motor test. Runs ONE drive motor at a time so you can check that each
 * name in the robot configuration really is that wheel, and which way it spins.
 *
 * Put the robot on blocks so the wheels are off the floor.
 *
 * Controls (gamepad1 or gamepad2):
 *   D-pad left / right : pick a motor
 *   Cross (hold)       : run the picked motor at +TEST_POWER
 *   Circle (hold)      : run the picked motor at -TEST_POWER
 *
 * Every motor runs with NO reversal here, so the result tells you how to set
 * that wheel's _REVERSED flag in BioBuzzTeleOp:
 *   Cross makes the wheel roll FORWARD  -> its _REVERSED flag = false
 *   Cross makes the wheel roll BACKWARD -> its _REVERSED flag = true
 */
@TeleOp(name = "Test: Drive Motors", group = "Test")
public class DriveMotorTest extends OpMode {

    private static final double TEST_POWER = 0.30;

    private static final String[] NAMES = {
            "frontLeftMotor", "frontRightMotor", "backLeftMotor", "backRightMotor"
    };
    private static final String[] WHEELS = {
            "FRONT LEFT", "FRONT RIGHT", "BACK LEFT", "BACK RIGHT"
    };

    private final DcMotor[] motors = new DcMotor[NAMES.length];
    private int selected = 0;
    private boolean lastLeft = false;
    private boolean lastRight = false;

    @Override
    public void init() {
        for (int i = 0; i < NAMES.length; i++) {
            try {
                DcMotor m = hardwareMap.get(DcMotor.class, NAMES[i]);
                m.setDirection(DcMotorSimple.Direction.FORWARD);
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                m.setPower(0);
                motors[i] = m;
            } catch (Exception e) {
                motors[i] = null;
            }
        }
        telemetry.addLine("Robot on blocks, wheels off the floor.");
        telemetry.addLine("D-pad left/right picks a motor. Hold Cross (+) or Circle (-).");
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addData(NAMES[i], motors[i] == null ? "MISSING" : "OK");
        }
    }

    @Override
    public void loop() {
        boolean left = gamepad1.dpad_left || gamepad2.dpad_left;
        boolean right = gamepad1.dpad_right || gamepad2.dpad_right;
        if (left && !lastLeft) selected = (selected + NAMES.length - 1) % NAMES.length;
        if (right && !lastRight) selected = (selected + 1) % NAMES.length;
        lastLeft = left;
        lastRight = right;

        double power = 0;
        if (gamepad1.a || gamepad2.a) power = TEST_POWER;
        else if (gamepad1.b || gamepad2.b) power = -TEST_POWER;

        for (int i = 0; i < motors.length; i++) {
            if (motors[i] != null) motors[i].setPower(i == selected ? power : 0);
        }

        DcMotor m = motors[selected];
        telemetry.addData("Picked", "%s  (%d of %d)", NAMES[selected], selected + 1, NAMES.length);
        telemetry.addData("Should be", "%s wheel", WHEELS[selected]);
        if (m == null) {
            telemetry.addLine("MISSING: no device named " + NAMES[selected]
                    + " in the active configuration.");
        } else {
            Set<String> hubs = hardwareMap.getNamesOf(m.getController());
            telemetry.addData("Config says", "%s, motor port %d",
                    hubs.isEmpty() ? "unknown hub" : hubs.iterator().next(), m.getPortNumber());
            telemetry.addData("Power", "%+.2f", power);
            telemetry.addData("Encoder", "%d ticks (stays 0 if no encoder cable)",
                    m.getCurrentPosition());
        }
        telemetry.addLine();
        telemetry.addLine("Only the wheel named above should move. If another wheel moves,");
        telemetry.addLine("the configuration names or ports are swapped.");
        telemetry.addLine("Cross: wheel rolls FORWARD -> _REVERSED = false");
        telemetry.addLine("Cross: wheel rolls BACKWARD -> _REVERSED = true");
    }

    @Override
    public void stop() {
        for (DcMotor m : motors) {
            if (m != null) m.setPower(0);
        }
    }
}
