package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.Set;

/**
 * Intake servo test. Runs ONE intake servo at a time, at full speed either way,
 * and shows how the program found it, so you can tell a configuration problem
 * from a wiring problem from a wrong servo type.
 *
 * Each servo is found the same way BioBuzzTeleOp finds it: first as a
 * Continuous Rotation Servo, and if that fails, as a plain Servo driven by
 * position (0.5 = stop).
 *
 * Controls (gamepad1 or gamepad2):
 *   D-pad left / right : pick the left servo, the right servo, or both
 *   Cross (hold)       : run at +1.0
 *   Circle (hold)      : run at -1.0
 *   D-pad up / down    : stop trim +/-0.01, to find where a servo really stops
 *
 * Both servos run with NO reversal here.
 *
 * What you see, and what it usually means:
 *   MISSING                      the name isn't in the active configuration
 *   Servo (pos), turns to one end and stops
 *                                a positional servo, or a dual-mode servo
 *                                (e.g. REV Smart Robot Servo) still in
 *                                standard mode: reprogram it to continuous
 *   CR servo, nothing at all, no hum
 *                                plugged into a different port than the
 *                                configuration says, or the plug is backwards
 *   Creeps with no button held   0.5 / 0 isn't exactly stop for that servo:
 *                                configure it as Continuous Rotation Servo,
 *                                or note the trim that stops it
 */
@TeleOp(name = "Test: Intake Servos", group = "Test")
public class IntakeServoTest extends OpMode {

    private static final String[] NAMES = {"intakeLeftServo", "intakeRightServo"};
    private static final String[] CHOICES = {"LEFT only", "RIGHT only", "BOTH"};
    private static final double TRIM_STEP = 0.01;

    private final CRServo[] crServos = new CRServo[NAMES.length];
    private final Servo[] posServos = new Servo[NAMES.length];
    private final double[] commanded = new double[NAMES.length];

    private int choice = 0;
    private double trim = 0.0;
    private boolean lastLeft, lastRight, lastUp, lastDown;

    @Override
    public void init() {
        for (int i = 0; i < NAMES.length; i++) {
            try {
                CRServo s = hardwareMap.get(CRServo.class, NAMES[i]);
                s.setDirection(DcMotorSimple.Direction.FORWARD);
                s.setPower(0);
                crServos[i] = s;
            } catch (Exception notCr) {
                try {
                    Servo s = hardwareMap.get(Servo.class, NAMES[i]);
                    s.setDirection(Servo.Direction.FORWARD);
                    s.setPosition(0.5);
                    posServos[i] = s;
                } catch (Exception missing) {
                    // Neither type: shown as MISSING.
                }
            }
        }
        telemetry.addLine("D-pad left/right picks a servo. Hold Cross (+1) or Circle (-1).");
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addData(NAMES[i], typeOf(i));
        }
    }

    @Override
    public void loop() {
        boolean left = gamepad1.dpad_left || gamepad2.dpad_left;
        boolean right = gamepad1.dpad_right || gamepad2.dpad_right;
        boolean up = gamepad1.dpad_up || gamepad2.dpad_up;
        boolean down = gamepad1.dpad_down || gamepad2.dpad_down;
        if (left && !lastLeft) choice = (choice + CHOICES.length - 1) % CHOICES.length;
        if (right && !lastRight) choice = (choice + 1) % CHOICES.length;
        if (up && !lastUp) trim = Math.min(0.20, trim + TRIM_STEP);
        if (down && !lastDown) trim = Math.max(-0.20, trim - TRIM_STEP);
        lastLeft = left;
        lastRight = right;
        lastUp = up;
        lastDown = down;

        double power = 0;
        if (gamepad1.a || gamepad2.a) power = 1.0;
        else if (gamepad1.b || gamepad2.b) power = -1.0;

        for (int i = 0; i < NAMES.length; i++) {
            boolean picked = choice == 2 || choice == i;
            double p = picked && power != 0 ? power : trim;
            commanded[i] = p;
            if (crServos[i] != null) {
                crServos[i].setPower(clip(p, -1, 1));
            } else if (posServos[i] != null) {
                posServos[i].setPosition(clip(0.5 + 0.5 * p, 0, 1));
            }
        }

        telemetry.addData("Picked", CHOICES[choice]);
        telemetry.addData("Button", power > 0 ? "+1.0" : power < 0 ? "-1.0" : "none (stop)");
        telemetry.addData("Stop trim", "%+.2f  (D-pad up/down)", trim);
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addLine();
            telemetry.addData(NAMES[i], typeOf(i));
            if (crServos[i] != null) {
                telemetry.addData("  Config says", where(crServos[i].getController(),
                        crServos[i].getPortNumber()));
                telemetry.addData("  Power", "%+.2f", clip(commanded[i], -1, 1));
                telemetry.addData("  PWM", crServos[i].getController().getPwmStatus());
            } else if (posServos[i] != null) {
                telemetry.addData("  Config says", where(posServos[i].getController(),
                        posServos[i].getPortNumber()));
                telemetry.addData("  Position", "%.2f  (0.5 = stop)",
                        clip(0.5 + 0.5 * commanded[i], 0, 1));
                telemetry.addData("  PWM", posServos[i].getController().getPwmStatus());
            }
        }
        telemetry.addLine();
        telemetry.addLine("Check each servo is really plugged into the hub and port above,");
        telemetry.addLine("black/brown wire on the ground mark beside the port.");
    }

    /** "Control Hub, servo port 0": where the active configuration puts it. */
    private String where(HardwareDevice controller, int port) {
        Set<String> hubs = hardwareMap.getNamesOf(controller);
        String hub = hubs.isEmpty() ? "unknown hub" : hubs.iterator().next();
        return hub + ", servo port " + port;
    }

    @Override
    public void stop() {
        for (int i = 0; i < NAMES.length; i++) {
            if (crServos[i] != null) crServos[i].setPower(0);
            if (posServos[i] != null) posServos[i].setPosition(0.5);
        }
    }

    private String typeOf(int i) {
        if (crServos[i] != null) return "CR servo";
        if (posServos[i] != null) return "Servo (pos)";
        return "MISSING";
    }

    private static double clip(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
