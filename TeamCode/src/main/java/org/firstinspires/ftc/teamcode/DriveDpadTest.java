package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.Set;

/**
 * Drive D-pad test. Spins ONE drive wheel at a time from the driver's D-pad
 * (gamepad2). It uses the same motor names and _REVERSED flags as
 * BioBuzzTeleOp, so it checks the TeleOp's drive settings exactly as they are.
 *
 * Put the robot on blocks so the wheels are off the floor.
 *
 * Controls (gamepad2 only), hold to run:
 *   D-pad up    : FRONT LEFT wheel
 *   D-pad right : FRONT RIGHT wheel
 *   D-pad down  : BACK RIGHT wheel
 *   D-pad left  : BACK LEFT wheel
 *   (clockwise around the robot, starting at the front left)
 *
 * Every wheel should roll FORWARD. If one rolls backward, flip that wheel's
 * _REVERSED flag in BioBuzzTeleOp (block 2), upload, and test again.
 * If a different wheel moves than the one named, the robot configuration has
 * two motor names or ports swapped: fix the configuration, not the code.
 */
@TeleOp(name = "Test: Drive D-pad", group = "Test")
public class DriveDpadTest extends OpMode {

    private static final double TEST_POWER = 0.30;

    // Index order: D-pad up, right, down, left.
    private static final String[] BUTTONS = {
            "D-pad up", "D-pad right", "D-pad down", "D-pad left"
    };
    private static final String[] WHEELS = {
            "FRONT LEFT", "FRONT RIGHT", "BACK RIGHT", "BACK LEFT"
    };
    private static final String[] NAMES = {
            BioBuzzTeleOp.NAME_FRONT_LEFT, BioBuzzTeleOp.NAME_FRONT_RIGHT,
            BioBuzzTeleOp.NAME_BACK_RIGHT, BioBuzzTeleOp.NAME_BACK_LEFT
    };
    private static final String[] FLAGS = {
            "FRONT_LEFT_REVERSED", "FRONT_RIGHT_REVERSED",
            "BACK_RIGHT_REVERSED", "BACK_LEFT_REVERSED"
    };
    private static final boolean[] REVERSED = {
            BioBuzzTeleOp.FRONT_LEFT_REVERSED, BioBuzzTeleOp.FRONT_RIGHT_REVERSED,
            BioBuzzTeleOp.BACK_RIGHT_REVERSED, BioBuzzTeleOp.BACK_LEFT_REVERSED
    };

    private final DcMotor[] motors = new DcMotor[NAMES.length];

    @Override
    public void init() {
        for (int i = 0; i < NAMES.length; i++) {
            try {
                DcMotor m = hardwareMap.get(DcMotor.class, NAMES[i]);
                m.setDirection(REVERSED[i] ? DcMotorSimple.Direction.REVERSE
                                           : DcMotorSimple.Direction.FORWARD);
                m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                m.setPower(0);
                motors[i] = m;
            } catch (Exception e) {
                motors[i] = null;
            }
        }
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Robot on blocks, wheels off the floor. Press Start.");
        addWheelLines(new boolean[NAMES.length]);
    }

    @Override
    public void loop() {
        boolean[] held = {
                gamepad2.dpad_up, gamepad2.dpad_right, gamepad2.dpad_down, gamepad2.dpad_left
        };
        for (int i = 0; i < motors.length; i++) {
            if (motors[i] != null) motors[i].setPower(held[i] ? TEST_POWER : 0);
        }

        telemetry.addLine("Hold a D-pad button on gamepad2 (driver).");
        telemetry.addLine("Every wheel should roll FORWARD.");
        addWheelLines(held);
        telemetry.addLine();
        telemetry.addLine("Rolls backward -> flip that flag in BioBuzzTeleOp block 2.");
        telemetry.addLine("Another wheel moves -> names or ports are swapped");
        telemetry.addLine("  in the robot configuration.");
        telemetry.addLine("Nothing moves -> is this controller gamepad2?");
        telemetry.addLine("  (Options + Circle assigns it.)");
    }

    @Override
    public void stop() {
        for (DcMotor m : motors) {
            if (m != null) m.setPower(0);
        }
    }

    /** One block per wheel: button, wheel, state, flag, and where it's plugged in. */
    private void addWheelLines(boolean[] held) {
        for (int i = 0; i < NAMES.length; i++) {
            DcMotor m = motors[i];
            String state = m == null ? "MISSING" : (held[i] ? "RUNNING" : "stopped");
            telemetry.addLine(BUTTONS[i] + ": " + WHEELS[i] + " wheel, " + state);
            if (m == null) {
                telemetry.addLine("    no device named " + NAMES[i] + " in the configuration");
            } else {
                Set<String> hubs = hardwareMap.getNamesOf(m.getController());
                telemetry.addLine(String.format("    %s = %b, %s, motor port %d",
                        FLAGS[i], REVERSED[i],
                        hubs.isEmpty() ? "unknown hub" : hubs.iterator().next(),
                        m.getPortNumber()));
            }
        }
    }
}
