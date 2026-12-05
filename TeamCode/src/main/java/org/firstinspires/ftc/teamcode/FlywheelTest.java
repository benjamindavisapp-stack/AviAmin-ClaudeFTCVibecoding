package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.Locale;

/**
 * Flywheel test. Runs the flywheel at true full power (no speed loop) and
 * measures its top speed with the belt and wheel attached, then works out a
 * starting point for the speed-loop tuning in BioBuzzTeleOp, using the FTC
 * motor PIDF tuning guide's rule:
 *     F = 32767 / top speed in ticks per second
 *     P = 0.1 x F,   I = 0.1 x P,   D = 0
 *
 * Use a charged battery: the top speed, and so F, depends on the voltage.
 *
 * Controls (gamepad1):
 *   R2 (hold) : full power
 *   Cross     : clear the measured top speed
 */
@TeleOp(name = "Test: Flywheel", group = "Test")
public class FlywheelTest extends OpMode {

    private static final String  NAME          = "flywheelMotor";
    private static final double  TICKS_PER_REV = 28.0;   // same as BioBuzzTeleOp: 1:1 goBILDA
    private static final boolean REVERSED      = false;  // same as FLYWHEEL_REVERSED
    private static final double  TRIGGER       = 0.15;

    private DcMotorEx flywheel;
    private PIDFCoefficients sdkPidf;
    private double smoothedTps = 0.0;
    private double peakTps = 0.0;

    @Override
    public void init() {
        try {
            flywheel = hardwareMap.get(DcMotorEx.class, NAME);
        } catch (Exception e) {
            flywheel = null;
        }
        if (flywheel == null) {
            telemetry.addLine("MISSING: no motor named " + NAME + " in the active configuration.");
            return;
        }
        flywheel.setDirection(REVERSED ? DcMotorSimple.Direction.REVERSE
                                       : DcMotorSimple.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        try {
            sdkPidf = flywheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        } catch (Exception e) {
            sdkPidf = null;
        }
        // No speed loop: setPower(1.0) is then really 100%.
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setPower(0.0);
        telemetry.addLine("Hold R2 until Top speed stops rising (about 3 s).");
    }

    @Override
    public void loop() {
        if (flywheel == null) {
            telemetry.addLine("MISSING: no motor named " + NAME + " in the active configuration.");
            return;
        }

        boolean running = gamepad1.right_trigger > TRIGGER;
        flywheel.setPower(running ? 1.0 : 0.0);
        if (gamepad1.a) peakTps = 0.0;

        // Smooth the reading a little so one noisy sample can't set the peak.
        double tps = Math.abs(flywheel.getVelocity());
        smoothedTps = 0.8 * smoothedTps + 0.2 * tps;
        if (running) peakTps = Math.max(peakTps, smoothedTps);

        telemetry.addData("R2", running ? "FULL POWER" : "off (coasting)");
        telemetry.addData("Battery", batteryText());
        telemetry.addData("Speed now", "%.0f ticks/s = %.0f motor RPM",
                smoothedTps, smoothedTps * 60.0 / TICKS_PER_REV);
        telemetry.addData("Top speed", "%.0f ticks/s = %.0f motor RPM   (Cross = clear)",
                peakTps, peakTps * 60.0 / TICKS_PER_REV);

        if (peakTps > 100.0) {
            double f = 32767.0 / peakTps;
            double p = 0.1 * f;
            double i = 0.1 * p;
            telemetry.addLine();
            telemetry.addLine("Copy into BioBuzzTeleOp, block 4:");
            telemetry.addLine(String.format(Locale.US, "FLYWHEEL_P = %.3f;", p));
            telemetry.addLine(String.format(Locale.US, "FLYWHEEL_I = %.3f;", i));
            telemetry.addLine("FLYWHEEL_D = 0.0;");
            telemetry.addLine(String.format(Locale.US, "FLYWHEEL_F = %.3f;", f));
            telemetry.addLine(String.format(Locale.US,
                    "Keep FLYWHEEL_MAX_RPM at or below about %.0f RPM.",
                    0.95 * peakTps * 60.0 / TICKS_PER_REV));
        }
        if (sdkPidf != null) {
            telemetry.addLine();
            telemetry.addData("SDK default PIDF", "p %.3f  i %.3f  d %.3f  f %.3f",
                    sdkPidf.p, sdkPidf.i, sdkPidf.d, sdkPidf.f);
        }
    }

    @Override
    public void stop() {
        if (flywheel != null) flywheel.setPower(0.0);
    }

    private String batteryText() {
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double volts = sensor.getVoltage();
            if (volts > 0) {
                return String.format(Locale.US, "%.2f V%s", volts,
                        volts < 12.5 ? "   (charge it for a fair top speed)" : "");
            }
        }
        return "unknown";
    }
}
