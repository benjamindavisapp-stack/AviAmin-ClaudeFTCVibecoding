/* ============================================================================
 *  BIO BUZZ TELEOP  --  FTC / REV Control Hub / PS4 controller
 * ----------------------------------------------------------------------------
 *  Control map (from the team spreadsheet):
 *
 *    Square  (gamepad1.x)  -> Intake motor + both intake servos  ON/OFF toggle
 *                             motor CCW, right servo CCW, left servo CW
 *    D-pad left (hold)     -> Intake motor + servos run BACKWARDS (clear a jam)
 *    R2      (right_trigger) -> Flywheel ON/OFF toggle (tap), speed set with
 *                             D-pad up / down, spins CW
 *    L-stick X (left_stick_x) -> Turret, left = CCW, right = CW
 *                             uses encoder, soft limits + position hold
 *    L2      (left_trigger) -> Transfer motor, runs while held
 *    Cross   (gamepad1.a)  -> Both launch servos at once
 *                             right CCW, left CW (hold to fire by default)
 *    Triangle (gamepad1.y) -> Drive: SLOW mode on / off
 *    L1      (left_bumper) -> PANIC: cuts everything until released
 *                             (L1 on EITHER controller, so the driver can stop it too)
 *
 *  Mecanum drive, FIELD-CENTRIC (gamepad2 by default, see DRIVE_ON_GAMEPAD1):
 *    L-stick  -> move relative to the FIELD (up = away from the driver)
 *    R-stick X -> turn
 *    Options  -> reset "forward" to the way the robot faces right now
 *    D-pad right -> switch FIELD-centric <-> ROBOT-centric
 *    The heading is zeroed at INIT, so point the robot AWAY from the driver
 *    before pressing INIT. If the IMU is missing the drive still works, but
 *    robot-centric.
 *
 *    Set DRIVE_ON_GAMEPAD1 = true for a one-controller robot: the drive takes
 *    gamepad1's sticks and the turret moves to D-pad left / right, so intake
 *    reverse moves to Circle and the field/robot switch moves to Share.
 *
 *  IMPORTANT (FTC + PS4): the SDK names buttons after the Xbox layout.
 *    PS4 Cross  = gamepad1.a
 *    PS4 Circle = gamepad1.b
 *    PS4 Square = gamepad1.x
 *    PS4 Triang = gamepad1.y
 *    PS4 L2/R2  = left_trigger / right_trigger (analog 0..1)
 *
 *  If a device is not in the robot configuration the OpMode does NOT crash;
 *  the missing name is listed on the Driver Station telemetry instead.
 * ========================================================================== */

package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

@TeleOp(name = "Bio Buzz TeleOp", group = "Competition")
public class BioBuzzTeleOp extends LinearOpMode {

    /* ========================================================================
     *  1. HARDWARE NAMES  --  must match the robot configuration EXACTLY
     *     (case sensitive, no spaces)
     * ====================================================================== */
    private static final String NAME_INTAKE_MOTOR = "intakeMotor";
    private static final String NAME_INTAKE_RIGHT = "intakeRightServo";
    private static final String NAME_INTAKE_LEFT  = "intakeLeftServo";

    private static final String NAME_FLYWHEEL     = "flywheelMotor";
    private static final String NAME_TURRET       = "turretMotor";
    private static final String NAME_TRANSFER     = "transferMotor";

    private static final String NAME_LAUNCH_RIGHT = "launchRightServo";
    private static final String NAME_LAUNCH_LEFT  = "launchLeftServo";

    private static final String NAME_FRONT_LEFT   = "frontLeftMotor";
    private static final String NAME_FRONT_RIGHT  = "frontRightMotor";
    private static final String NAME_BACK_LEFT    = "backLeftMotor";
    private static final String NAME_BACK_RIGHT   = "backRightMotor";
    private static final String NAME_IMU          = "imu";   // Control Hub default name

    /* ========================================================================
     *  2. DIRECTION FLAGS  --  flip ONE boolean if something spins backwards
     * ====================================================================== */
    private static final boolean INTAKE_MOTOR_REVERSED       = false; // CCW = FORWARD
    private static final boolean LEFT_INTAKE_SERVO_REVERSED  = true;  // left runs CW, right CCW
    private static final boolean RIGHT_INTAKE_SERVO_REVERSED = false;
    private static final boolean FLYWHEEL_REVERSED           = false; // CW = FORWARD
    private static final boolean TURRET_REVERSED             = false; // stick left = CCW
    private static final boolean LEFT_LAUNCH_SERVO_REVERSED  = true;  // left runs CW, right CCW
    private static final boolean RIGHT_LAUNCH_SERVO_REVERSED = false;

    // Set from a test on this robot (front wheels belt-driven, back wheels on
    // 90 degree gearboxes): only the back left runs reversed, not the usual
    // whole left side. Re-check after any drivetrain change: robot on blocks,
    // push the drive stick straight up, and every wheel must roll forward.
    private static final boolean FRONT_LEFT_REVERSED  = false; // rolled backward when true
    private static final boolean BACK_LEFT_REVERSED   = true;
    private static final boolean FRONT_RIGHT_REVERSED = false;
    private static final boolean BACK_RIGHT_REVERSED  = false;

    /* ========================================================================
     *  3. INTAKE
     * ====================================================================== */
    private static final double INTAKE_MOTOR_POWER = 1.00;
    private static final double INTAKE_SERVO_POWER = 1.00;

    /* ========================================================================
     *  4. FLYWHEEL  (R2)
     *     TICKS_PER_REV depends on the gearbox (see table below).
     *     goBILDA CPR = 28 x gear ratio  (free speed in brackets):
     *        1:1    ->   28.0  (6000)    3.7:1  ->  103.8  (1620)
     *        5.2:1  ->  145.6  (1150)   13.7:1  ->  383.6   (435)
     *       19.2:1  ->  537.7   (312)   26.9:1  ->  753.2   (223)
     *       50.9:1  -> 1425.2   (117)   99.5:1  -> 2786.0    (60)
     *     Keep FLYWHEEL_MAX_RPM below the motor's free speed (a 1:1 tests at
     *     about 5400), or the target can't be reached and READY never shows.
     *     All RPM values are the MOTOR shaft, before the belt to the wheel.
     * ====================================================================== */
    private static final double TICKS_PER_REV       = 28.0;   // 1:1 goBILDA (6000 RPM)
    private static final double FLYWHEEL_MIN_RPM    = 1000.0;
    private static final double FLYWHEEL_MAX_RPM    = 5400.0; // goBILDA's tested speed
    private static final double FLYWHEEL_START_RPM  = 2500.0; // raise with D-pad up as needed
    private static final double FLYWHEEL_STEP_RPM   = 100.0;  // per D-pad press
    private static final double FLYWHEEL_REPEAT_SEC = 0.10;   // auto-repeat while held

    // Speed-loop tuning (PIDF). With FLYWHEEL_F = 0 the SDK's defaults are used.
    // To tune: run "Test: Flywheel", let it measure the top speed, then copy
    // the four numbers it shows here. Raise P if speed recovers slowly after a
    // shot; lower it if the speed hunts up and down.
    private static final double FLYWHEEL_P = 0.0;
    private static final double FLYWHEEL_I = 0.0;
    private static final double FLYWHEEL_D = 0.0;
    private static final double FLYWHEEL_F = 0.0;

    /* ========================================================================
     *  5. TURRET  (left stick X, encoder)
     *     The encoder is reset to 0 at init, so the turret MUST start centered.
     * ====================================================================== */
    private static final double TURRET_MAX_POWER      = 0.60;
    private static final double TURRET_DEADBAND       = 0.08;
    private static final boolean TURRET_SOFT_LIMITS   = true;
    private static final int    TURRET_MIN_TICKS      = -1200; // tune to your robot
    private static final int    TURRET_MAX_TICKS      =  1200;
    private static final boolean TURRET_HOLD          = true;  // resist being pushed when idle
    private static final double TURRET_HOLD_KP        = 0.0025;
    private static final double TURRET_HOLD_MAX_POWER = 0.30;

    /* ========================================================================
     *  6. TRANSFER  (L2)
     * ====================================================================== */
    private static final double TRANSFER_POWER = 1.00;

    /* ========================================================================
     *  7. LAUNCH SERVOS  (Cross)
     * ====================================================================== */
    private static final double LAUNCH_STOW_POS = 0.00;
    private static final double LAUNCH_FIRE_POS = 1.00;
    private static final boolean LAUNCH_TOGGLE  = false; // false = hold to fire
    private static final double TRIGGER_THRESHOLD = 0.15;
    private static final double TRIGGER_RELEASE   = 0.05; // R2 tap counts again only below this

    /* ========================================================================
     *  8. MECANUM DRIVE  (field-centric)
     * ====================================================================== */
    // false = drive on gamepad2 (two drivers; the gamepad1 map above is unchanged)
    // true  = drive on gamepad1 too; the turret then moves to D-pad left / right
    private static final boolean DRIVE_ON_GAMEPAD1 = false;
    // The driver switches field/robot-centric with D-pad right (Share when
    // DRIVE_ON_GAMEPAD1, since the turret owns the D-pad), in case the IMU
    // drifts. The operator (gamepad1) switches slow mode with Triangle.

    private static final double DRIVE_MAX_POWER   = 1.00;  // lower to tame the robot
    private static final double DRIVE_SLOW_POWER  = 0.40;  // max power in SLOW mode (Triangle)
    private static final double DRIVE_DEADBAND    = 0.05;
    private static final double STRAFE_CORRECTION = 1.10;  // mecanum strafes a bit slow
    private static final double TURRET_DPAD_POWER = 0.40;  // only if DRIVE_ON_GAMEPAD1

    // How the Control Hub is MOUNTED on the robot. Wrong values = the robot
    // drives off at an angle or the heading drifts when it tilts.
    //   LOGO: the side with the REV logo     USB: the side with the USB ports
    private static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    /* ========================================================================
     *  RUNTIME STATE
     * ====================================================================== */
    private DcMotor intakeMotor;
    private CRServo intakeRightCR;
    private CRServo intakeLeftCR;
    private Servo   intakeRightServo;   // fallback if configured as plain "Servo"
    private Servo   intakeLeftServo;

    private DcMotorEx flywheel;
    private DcMotor   turret;
    private DcMotor   transfer;

    private Servo launchRight;
    private Servo launchLeft;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private IMU     imu;

    private boolean imuReady    = false;
    private String  imuStatus   = "not found";
    private boolean lastOptions = false;
    private double  headingRad  = 0.0;
    private int     imuBadReads = 0;     // yaw reads that came back NaN / infinite
    private double  flPower = 0.0, frPower = 0.0, blPower = 0.0, brPower = 0.0;

    private boolean fieldCentric        = true;   // driver's D-pad right flips (needs the IMU)
    private boolean slowMode            = false;  // Triangle flips
    private boolean lastDriveModeButton = false;
    private boolean lastTriangle        = false;

    private final List<String> missing = new ArrayList<>();

    private boolean intakeOn  = false;
    private boolean intakeReversing = false;      // D-pad left held
    private double  intakeMotorCmd  = 0.0;
    private double  intakeServoCmd  = 0.0;
    private boolean launchOn  = false;

    private boolean lastSquare = false;
    private boolean lastCross  = false;

    private double flywheelTargetRpm = FLYWHEEL_START_RPM;
    private int    lastSpeedDir      = 0;
    private double nextSpeedAdjust   = 0.0;
    private boolean flywheelOn             = false;  // R2 taps this on / off
    private boolean r2Down                 = false;  // R2 pressed, with a release margin
    private boolean flywheelVelocityFailed = false;
    private boolean flywheelRunning        = false;  // spin was commanded last loop
    private String  flywheelPidf           = "SDK default";

    private int    turretHoldTarget = 0;
    private double turretPower      = 0.0;
    private int    turretPos        = 0;

    private double  flywheelCommandedTps = 0.0;

    private boolean detailedTelemetry = true;   // R1 flips between detail and compact
    private boolean lastRightBumper   = false;
    private long    lastLoopNs        = 0;
    private double  lastLoopMs        = 0.0;

    /* ========================================================================
     *  MAIN LOOP
     * ====================================================================== */
    @Override
    public void runOpMode() {

        initHardware();

        telemetry.addLine("=== BIO BUZZ TELEOP ===");
        telemetry.addLine("Square: intake ON/OFF | "
                + (DRIVE_ON_GAMEPAD1 ? "Circle" : "D-pad left") + " (hold): intake reverse");
        telemetry.addLine("R2 (tap): flywheel ON/OFF (D-pad up/down = RPM)");
        telemetry.addLine(DRIVE_ON_GAMEPAD1
                ? "D-pad L/R: turret | L2: transfer"
                : "L-stick: turret | L2: transfer");
        telemetry.addLine("Cross: launch | L1: PANIC STOP");
        telemetry.addLine("Triangle: drive slow mode");
        telemetry.addLine("");
        telemetry.addLine("DRIVE (" + (DRIVE_ON_GAMEPAD1 ? "gamepad1" : "gamepad2")
                + "): L-stick move, R-stick turn");
        telemetry.addLine("Options: reset field heading | "
                + (DRIVE_ON_GAMEPAD1 ? "Share" : "D-pad right") + ": field/robot-centric");
        if (imuReady) {
            telemetry.addLine("Field-centric ON. Robot must face AWAY from the driver now.");
        } else {
            telemetry.addLine("!! IMU " + imuStatus + ": drive is ROBOT-centric !!");
        }
        if (!missing.isEmpty()) {
            telemetry.addLine("");
            telemetry.addLine("!! MISSING DEVICES !!");
            for (String name : missing) telemetry.addLine("   " + name);
            telemetry.addLine("Fix the robot config, then re-init.");
        }
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            stopEverything();
            return;
        }

        while (opModeIsActive()) {

            // ---- loop timing ----
            long nowNs = System.nanoTime();
            if (lastLoopNs != 0) lastLoopMs = (nowNs - lastLoopNs) / 1_000_000.0;
            lastLoopNs = nowNs;

            // ---- R1 toggles the telemetry view ----
            if (gamepad1.right_bumper && !lastRightBumper) detailedTelemetry = !detailedTelemetry;
            lastRightBumper = gamepad1.right_bumper;

            // ---- panic stop: cut every actuator while L1 (either pad) is held ----
            if (gamepad1.left_bumper || gamepad2.left_bumper) {
                panicStop();
                updateTelemetry();
                telemetry.update();
                idle();
                continue;
            }

            updateDrive();
            updateIntake();
            updateLaunch();
            updateFlywheel();
            updateTurret();
            updateTransfer();

            updateTelemetry();
            telemetry.update();
        }

        stopEverything();
    }

    /* ========================================================================
     *  INIT
     * ====================================================================== */
    private void initHardware() {
        // ---- bulk reads: each hub answers all its encoder reads in one message
        //      per loop instead of one message per read ----
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        intakeMotor = safeGet(DcMotor.class, NAME_INTAKE_MOTOR);

        // Continuous-rotation servos: prefer the CR-servo type, but fall back to a
        // plain "Servo" config (driven with setPosition) so either setup runs.
        intakeRightCR = tryGet(CRServo.class, NAME_INTAKE_RIGHT);
        if (intakeRightCR == null) intakeRightServo = safeGet(Servo.class, NAME_INTAKE_RIGHT);

        intakeLeftCR = tryGet(CRServo.class, NAME_INTAKE_LEFT);
        if (intakeLeftCR == null) intakeLeftServo = safeGet(Servo.class, NAME_INTAKE_LEFT);

        flywheel    = safeGet(DcMotorEx.class, NAME_FLYWHEEL);
        turret      = safeGet(DcMotor.class,   NAME_TURRET);
        transfer    = safeGet(DcMotor.class,   NAME_TRANSFER);

        launchRight = safeGet(Servo.class, NAME_LAUNCH_RIGHT);
        launchLeft  = safeGet(Servo.class, NAME_LAUNCH_LEFT);

        frontLeft   = safeGet(DcMotor.class, NAME_FRONT_LEFT);
        frontRight  = safeGet(DcMotor.class, NAME_FRONT_RIGHT);
        backLeft    = safeGet(DcMotor.class, NAME_BACK_LEFT);
        backRight   = safeGet(DcMotor.class, NAME_BACK_RIGHT);
        imu         = safeGet(IMU.class,     NAME_IMU);

        // ---- mecanum drive: brake so the robot stops when the sticks let go ----
        initDriveMotor(frontLeft,  FRONT_LEFT_REVERSED);
        initDriveMotor(frontRight, FRONT_RIGHT_REVERSED);
        initDriveMotor(backLeft,   BACK_LEFT_REVERSED);
        initDriveMotor(backRight,  BACK_RIGHT_REVERSED);

        // ---- IMU: heading for field-centric, zeroed at init ----
        if (imu != null) {
            try {
                imuReady = imu.initialize(new IMU.Parameters(
                        new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
                if (imuReady) {
                    imu.resetYaw();
                    imuStatus = "OK";
                } else {
                    imuStatus = "failed to start";
                }
            } catch (IllegalArgumentException e) {
                // HUB_LOGO and HUB_USB point the same way (e.g. both UP)
                imuReady  = false;
                imuStatus = "bad HUB_LOGO / HUB_USB";
            } catch (Exception e) {
                imuReady  = false;
                imuStatus = "error";
            }
        }

        // ---- intake motor: plain power control, counterclockwise ----
        if (intakeMotor != null) {
            intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            intakeMotor.setDirection(INTAKE_MOTOR_REVERSED
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            intakeMotor.setPower(0.0);
        }

        // ---- continuous-rotation intake servos ----
        setContinuousReversed(intakeRightCR, intakeRightServo, RIGHT_INTAKE_SERVO_REVERSED);
        setContinuousReversed(intakeLeftCR,  intakeLeftServo,  LEFT_INTAKE_SERVO_REVERSED);
        setContinuousPower(intakeRightCR, intakeRightServo, 0.0);
        setContinuousPower(intakeLeftCR,  intakeLeftServo,  0.0);

        // ---- flywheel: closed-loop velocity, clockwise ----
        if (flywheel != null) {
            flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            flywheel.setDirection(FLYWHEEL_REVERSED
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            if (FLYWHEEL_F > 0.0) {
                try {
                    flywheel.setVelocityPIDFCoefficients(
                            FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F);
                    flywheelPidf = "custom";
                } catch (Exception e) {
                    flywheelPidf = "custom REJECTED, SDK default";
                }
            }
            flywheel.setPower(0.0);
        }

        // ---- turret: encoder zeroed at start, brake when idle ----
        if (turret != null) {
            turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            turret.setDirection(TURRET_REVERSED
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
            turret.setPower(0.0);
            turretHoldTarget = 0;
        }

        // ---- transfer ----
        if (transfer != null) {
            transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            transfer.setDirection(DcMotorSimple.Direction.FORWARD);
            transfer.setPower(0.0);
        }

        // ---- launch servos ----
        if (launchRight != null) {
            launchRight.setDirection(RIGHT_LAUNCH_SERVO_REVERSED
                    ? Servo.Direction.REVERSE
                    : Servo.Direction.FORWARD);
            launchRight.setPosition(LAUNCH_STOW_POS);
        }
        if (launchLeft != null) {
            launchLeft.setDirection(LEFT_LAUNCH_SERVO_REVERSED
                    ? Servo.Direction.REVERSE
                    : Servo.Direction.FORWARD);
            launchLeft.setPosition(LAUNCH_STOW_POS);
        }
    }

    /* ========================================================================
     *  DRIVE  ->  field-centric mecanum
     *     L-stick = direction on the FIELD, R-stick X = turn, Options = re-zero
     *     D-pad right = field/robot-centric (Share if DRIVE_ON_GAMEPAD1)
     *     Operator: Triangle = slow mode
     * ====================================================================== */
    private void updateDrive() {
        Gamepad driver = DRIVE_ON_GAMEPAD1 ? gamepad1 : gamepad2;

        // ---- Options: "forward" becomes wherever the robot faces right now ----
        boolean options = driver.options;
        if (options && !lastOptions && imuReady) imu.resetYaw();
        lastOptions = options;

        // ---- switches: field/robot-centric (driver), slow mode (operator) ----
        boolean modeButton = driveModeButton();
        if (modeButton && !lastDriveModeButton) fieldCentric = !fieldCentric;
        lastDriveModeButton = modeButton;

        boolean triangle = gamepad1.y;            // PS4 Triangle
        if (triangle && !lastTriangle) slowMode = !slowMode;
        lastTriangle = triangle;

        double y    = -deadband(driver.left_stick_y, DRIVE_DEADBAND);  // stick up is negative
        double x    =  deadband(driver.left_stick_x, DRIVE_DEADBAND);
        double turn =  deadband(driver.right_stick_x, DRIVE_DEADBAND);

        // ---- rotate the stick vector from field frame into robot frame ----
        // (no IMU, or switched to robot-centric -> skip the rotation)
        if (imuReady) {
            // A bad read would turn every wheel power into NaN; keep the last
            // good heading for this loop instead.
            double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            if (Double.isNaN(yaw) || Double.isInfinite(yaw)) {
                imuBadReads++;
            } else {
                headingRad = yaw;
            }
        }
        if (imuReady && fieldCentric) {
            double cos = Math.cos(-headingRad);
            double sin = Math.sin(-headingRad);
            double robotX = x * cos - y * sin;
            double robotY = x * sin + y * cos;
            x = robotX;
            y = robotY;
        }
        x *= STRAFE_CORRECTION;

        // ---- mecanum mix, scaled so no wheel is asked for more than 100% ----
        double maxPower = slowMode ? DRIVE_SLOW_POWER : DRIVE_MAX_POWER;
        double denom = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(turn), 1.0);
        setDrivePowers(
                maxPower * (y + x + turn) / denom,   // front left
                maxPower * (y - x - turn) / denom,   // front right
                maxPower * (y - x + turn) / denom,   // back left
                maxPower * (y + x - turn) / denom);  // back right
    }

    /** Field/robot-centric switch on the drive controller: D-pad right, or Share when the turret owns the D-pad. */
    private boolean driveModeButton() {
        return DRIVE_ON_GAMEPAD1 ? gamepad1.share : gamepad2.dpad_right;
    }

    /* ========================================================================
     *  SQUARE  ->  intake motor + both servos, toggle
     *  D-pad left (held) -> both run backwards to clear a jam
     * ====================================================================== */
    private void updateIntake() {
        boolean square = gamepad1.x;              // PS4 Square
        if (square && !lastSquare) intakeOn = !intakeOn;
        lastSquare = square;

        intakeReversing = intakeReverseButton();

        if (intakeReversing) {
            intakeMotorCmd = -INTAKE_MOTOR_POWER;
            intakeServoCmd = -INTAKE_SERVO_POWER;
        } else {
            intakeMotorCmd = intakeOn ? INTAKE_MOTOR_POWER : 0.0;
            intakeServoCmd = intakeOn ? INTAKE_SERVO_POWER : 0.0;
        }

        if (intakeMotor != null) intakeMotor.setPower(intakeMotorCmd);
        setContinuousPower(intakeRightCR, intakeRightServo, intakeServoCmd);
        setContinuousPower(intakeLeftCR,  intakeLeftServo,  intakeServoCmd); // reversed at init
    }

    /** Hold to reverse the intake: D-pad left, or Circle when the turret owns the D-pad. */
    private boolean intakeReverseButton() {
        return DRIVE_ON_GAMEPAD1 ? gamepad1.b : gamepad1.dpad_left;
    }

    /* ========================================================================
     *  CROSS  ->  both launch servos together
     * ====================================================================== */
    private void updateLaunch() {
        boolean cross = gamepad1.a;               // PS4 Cross

        if (LAUNCH_TOGGLE) {
            if (cross && !lastCross) launchOn = !launchOn;
        } else {
            launchOn = cross;                     // hold to fire
        }
        lastCross = cross;

        double pos = launchOn ? LAUNCH_FIRE_POS : LAUNCH_STOW_POS;
        if (launchRight != null) launchRight.setPosition(pos);
        if (launchLeft  != null) launchLeft.setPosition(pos); // reversed at init
    }

    /* ========================================================================
     *  R2  ->  flywheel ON/OFF (tap), D-pad up/down changes RPM
     * ====================================================================== */
    private void updateFlywheel() {

        // ---- speed adjustment with auto-repeat ----
        int dir = 0;
        if (gamepad1.dpad_up)        dir =  1;
        else if (gamepad1.dpad_down) dir = -1;

        if (dir != 0) {
            double now = getRuntime();
            boolean firstPress = (dir != lastSpeedDir);
            if (firstPress || now >= nextSpeedAdjust) {
                flywheelTargetRpm = clamp(flywheelTargetRpm + dir * FLYWHEEL_STEP_RPM,
                                          FLYWHEEL_MIN_RPM, FLYWHEEL_MAX_RPM);
                nextSpeedAdjust = now + FLYWHEEL_REPEAT_SEC;
            }
            lastSpeedDir = dir;
        } else {
            lastSpeedDir = 0;
        }

        // ---- R2 tap toggles the flywheel. A press counts once it passes
        //      TRIGGER_THRESHOLD; the next press only after it drops below
        //      TRIGGER_RELEASE, so a trigger resting near the threshold
        //      can't toggle twice. ----
        boolean wasDown = r2Down;
        r2Down = gamepad1.right_trigger > (r2Down ? TRIGGER_RELEASE : TRIGGER_THRESHOLD);
        if (r2Down && !wasDown) flywheelOn = !flywheelOn;

        if (flywheel == null) return;

        if (!flywheelOn) {
            if (flywheelRunning) {
                stopFlywheel();                   // just switched off: always sent
            } else {
                flywheel.setPower(0.0);           // while idle: SDK re-sends every 0.5 s
            }
            return;
        }
        flywheelRunning = true;

        if (!flywheelVelocityFailed) {
            try {
                double ticksPerSecond = flywheelTargetRpm * TICKS_PER_REV / 60.0;
                flywheelCommandedTps = ticksPerSecond;
                flywheel.setVelocity(ticksPerSecond);
            } catch (Exception e) {
                // Closed loop unavailable: fall back to raw power. In
                // RUN_USING_ENCODER the SDK turns setPower(1.0) into a speed
                // target of only ~85% of the configured motor type's rated
                // speed, so switch the encoder loop off first for real 100%.
                flywheelVelocityFailed = true;
                flywheelCommandedTps = 0.0;
                flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                flywheel.setPower(1.0);
            }
        } else {
            flywheel.setPower(1.0);
        }
    }

    /**
     * Stops the flywheel. In closed loop the stop is sent as a velocity target:
     * the SDK skips a setPower(0) that matches the last power it sent less than
     * 0.5 s ago, and setVelocity() doesn't update that record, so a stop could
     * otherwise be delayed by up to half a second.
     */
    private void stopFlywheel() {
        if (flywheel == null) return;
        if (flywheelVelocityFailed) {
            flywheel.setPower(0.0);
        } else {
            flywheel.setVelocity(0.0);
        }
        flywheelCommandedTps = 0.0;
        flywheelRunning = false;
    }

    /* ========================================================================
     *  LEFT STICK X  ->  turret
     * ====================================================================== */
    private void updateTurret() {
        if (turret == null) return;

        double manual = turretManualPower();
        int pos = turret.getCurrentPosition();
        double power;

        if (manual != 0.0) {
            power = manual;
            turretHoldTarget = pos;               // hold wherever we stop
        } else if (TURRET_HOLD) {
            double error = turretHoldTarget - pos;
            power = clamp(error * TURRET_HOLD_KP,
                          -TURRET_HOLD_MAX_POWER, TURRET_HOLD_MAX_POWER);
        } else {
            power = 0.0;
        }

        if (TURRET_SOFT_LIMITS) {
            if (pos <= TURRET_MIN_TICKS && power < 0.0) power = 0.0;
            if (pos >= TURRET_MAX_TICKS && power > 0.0) power = 0.0;
        }

        turret.setPower(power);
        turretPower = power;
        turretPos = pos;
    }

    /** Left stick X normally; D-pad left/right when the drive owns gamepad1's sticks. */
    private double turretManualPower() {
        if (DRIVE_ON_GAMEPAD1) {
            if (gamepad1.dpad_right) return  TURRET_DPAD_POWER;   // CW
            if (gamepad1.dpad_left)  return -TURRET_DPAD_POWER;   // CCW
            return 0.0;
        }
        return deadband(gamepad1.left_stick_x, TURRET_DEADBAND) * TURRET_MAX_POWER;
    }

    /* ========================================================================
     *  L2  ->  transfer while held
     * ====================================================================== */
    private void updateTransfer() {
        if (transfer == null) return;
        boolean held = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        transfer.setPower(held ? TRANSFER_POWER : 0.0);
    }

    /* ========================================================================
     *  PANIC / SHUTDOWN
     * ====================================================================== */
    private void panicStop() {
        intakeOn = false;
        intakeReversing = false;
        launchOn = false;
        flywheelOn = false;   // stays off until R2 is tapped again; the target RPM is kept
        // Remember the buttons as they are now, so nothing held during the
        // panic counts as a fresh press when L1 is released.
        lastSquare = gamepad1.x;
        lastCross  = gamepad1.a;
        lastTriangle = gamepad1.y;
        lastDriveModeButton = driveModeButton();
        r2Down = gamepad1.right_trigger > TRIGGER_RELEASE;
        lastOptions = (DRIVE_ON_GAMEPAD1 ? gamepad1 : gamepad2).options;
        stopEverything();
    }

    private void stopEverything() {
        setDrivePowers(0.0, 0.0, 0.0, 0.0);

        intakeMotorCmd = 0.0;
        intakeServoCmd = 0.0;
        if (intakeMotor != null) intakeMotor.setPower(0.0);
        setContinuousPower(intakeRightCR, intakeRightServo, 0.0);
        setContinuousPower(intakeLeftCR,  intakeLeftServo,  0.0);

        stopFlywheel();
        if (turret   != null) turret.setPower(0.0);
        if (transfer != null) transfer.setPower(0.0);

        if (launchRight != null) launchRight.setPosition(LAUNCH_STOW_POS);
        if (launchLeft  != null) launchLeft.setPosition(LAUNCH_STOW_POS);
    }

    /* ========================================================================
     *  TELEMETRY
     * ====================================================================== */
    private void updateTelemetry() {
        if (detailedTelemetry) {
            detailedTelemetryView();
        } else {
            compactTelemetryView();
        }
    }

    /** Short, match-friendly summary. R1 switches to the detailed view. */
    private void compactTelemetryView() {
        telemetry.addLine("=== BIO BUZZ TELEOP ===");
        telemetry.addData("Loop", Math.round(lastLoopMs) + " ms   (R1 = detail)");

        telemetry.addData("Drive", driveModeText());

        telemetry.addData("Intake", intakeStateText());

        if (flywheel != null) {
            double rpm = flywheel.getVelocity() * 60.0 / TICKS_PER_REV;
            String state = !flywheelOn ? "OFF"
                    : (Math.abs(rpm - flywheelTargetRpm) <= 0.10 * flywheelTargetRpm ? "READY" : "SPIN");
            telemetry.addData("Flywheel", state + "  "
                    + Math.round(flywheelTargetRpm) + "/" + Math.round(rpm) + " RPM");
        } else {
            telemetry.addData("Flywheel", "MISSING");
        }

        if (turret != null) {
            String state = Math.abs(turretPower) > 0.01
                    ? "MOVING" : (TURRET_HOLD ? "HOLDING" : "IDLE");
            telemetry.addData("Turret", state + "  " + turretPos + " ticks");
        } else {
            telemetry.addData("Turret", "MISSING");
        }

        telemetry.addData("Transfer", gamepad1.left_trigger > TRIGGER_THRESHOLD ? "RUN" : "STOP");
        telemetry.addData("Launch", launchOn ? "FIRE" : "STOW");
        telemetry.addData("Missing", missing.isEmpty() ? "none" : missing.toString());
    }

    /** Full diagnostics: every mechanism, every input, every device. */
    private void detailedTelemetryView() {
        telemetry.addLine("=== BIO BUZZ TELEOP ===");
        telemetry.addData("Loop", fmt(lastLoopMs) + " ms   (R1 = compact)");
        telemetry.addData("Uptime", fmt(getRuntime()) + " s");

        // ----------------------------- drive ----------------------------
        Gamepad driver = DRIVE_ON_GAMEPAD1 ? gamepad1 : gamepad2;
        telemetry.addLine("-- DRIVE [" + (DRIVE_ON_GAMEPAD1 ? "gamepad1" : "gamepad2") + "] --");
        telemetry.addData("Mode", driveModeText());
        telemetry.addData("Speed", (slowMode ? "SLOW " + fmt(DRIVE_SLOW_POWER) : "FULL "
                + fmt(DRIVE_MAX_POWER)) + "   (Triangle = slow mode)");
        telemetry.addData("IMU", imuStatus
                + (imuBadReads > 0 ? "   (" + imuBadReads + " bad reads)" : ""));
        telemetry.addData("Heading", imuReady
                ? fmt(Math.toDegrees(headingRad)) + " deg   (Options = reset)" : "n/a");
        telemetry.addData("Sticks", "LX " + fmt(driver.left_stick_x)
                + "   LY " + fmt(driver.left_stick_y)
                + "   RX " + fmt(driver.right_stick_x));
        telemetry.addData("Front", "L " + fmt(flPower) + "   R " + fmt(frPower));
        telemetry.addData("Back",  "L " + fmt(blPower) + "   R " + fmt(brPower));

        // ---------------------------- intake ----------------------------
        telemetry.addLine("-- INTAKE [Square, " + (DRIVE_ON_GAMEPAD1 ? "Circle" : "D-pad left")
                + " = reverse] --");
        telemetry.addData("State", intakeStateText());
        telemetry.addData("Motor", fmt(intakeMotorCmd));
        telemetry.addData("Right servo", fmt(intakeServoCmd)
                + "   " + crType(intakeRightCR, intakeRightServo)
                + (RIGHT_INTAKE_SERVO_REVERSED ? " reversed" : ""));
        telemetry.addData("Left servo", fmt(intakeServoCmd)
                + "   " + crType(intakeLeftCR, intakeLeftServo)
                + (LEFT_INTAKE_SERVO_REVERSED ? " reversed" : ""));

        // --------------------------- flywheel ---------------------------
        telemetry.addLine("-- FLYWHEEL [R2 tap] --");
        if (flywheel == null) {
            telemetry.addData("State", "MISSING");
        } else {
            double actualRpm = flywheel.getVelocity() * 60.0 / TICKS_PER_REV;
            double error = actualRpm - flywheelTargetRpm;
            boolean ready = flywheelOn && Math.abs(error) <= 0.10 * flywheelTargetRpm;
            long percent = flywheelTargetRpm > 0
                    ? Math.round(100.0 * actualRpm / flywheelTargetRpm) : 0;

            telemetry.addData("State", !flywheelOn ? "OFF" : (ready ? "READY" : "SPINNING UP"));
            telemetry.addData("Target", Math.round(flywheelTargetRpm) + " RPM");
            telemetry.addData("Actual", Math.round(actualRpm) + " RPM  (" + percent + "%)");
            telemetry.addData("Error", Math.round(error) + " RPM");
            telemetry.addData("Commanded", Math.round(flywheelCommandedTps) + " ticks/s");
            telemetry.addData("Control", flywheelVelocityFailed ? "POWER FALLBACK"
                    : "closed loop, PIDF " + flywheelPidf);
        }

        // ---------------------------- turret ----------------------------
        telemetry.addLine("-- TURRET [" + (DRIVE_ON_GAMEPAD1 ? "D-pad L/R" : "L-stick") + "] --");
        if (turret == null) {
            telemetry.addData("State", "MISSING");
        } else {
            String state;
            if (Math.abs(turretPower) > 0.01) {
                boolean clockwise = (turretPower > 0.0) != TURRET_REVERSED;
                state = "MOVING " + (clockwise ? "CW" : "CCW");
            } else {
                state = TURRET_HOLD ? "HOLDING" : "IDLE";
            }
            telemetry.addData("State", state);
            telemetry.addData("Position", turretPos + " ticks");
            telemetry.addData("Soft limits", TURRET_SOFT_LIMITS
                    ? TURRET_MIN_TICKS + " .. " + TURRET_MAX_TICKS : "disabled");
            telemetry.addData("Power", fmt(turretPower));
            telemetry.addData("Hold target", turretHoldTarget + " ticks");
            telemetry.addData("At limit", turretLimitText());
        }

        // --------------------------- transfer ---------------------------
        telemetry.addLine("-- TRANSFER [L2] --");
        boolean transferOn = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        telemetry.addData("State", transfer == null ? "MISSING" : (transferOn ? "RUN" : "STOP"));
        telemetry.addData("Power", fmt(transferOn ? TRANSFER_POWER : 0.0));

        // ---------------------------- launch ----------------------------
        telemetry.addLine("-- LAUNCH [Cross] --");
        telemetry.addData("State", launchOn ? "FIRE" : "STOW");
        telemetry.addData("Right servo", fmt(launchOn ? LAUNCH_FIRE_POS : LAUNCH_STOW_POS)
                + (RIGHT_LAUNCH_SERVO_REVERSED ? "   reversed" : ""));
        telemetry.addData("Left servo", fmt(launchOn ? LAUNCH_FIRE_POS : LAUNCH_STOW_POS)
                + (LEFT_LAUNCH_SERVO_REVERSED ? "   reversed" : ""));
        telemetry.addData("Mode", LAUNCH_TOGGLE ? "toggle" : "hold to fire");

        // --------------------------- gamepad ----------------------------
        telemetry.addLine("-- GAMEPAD 1 --");
        telemetry.addData("Buttons", "Square " + bit(gamepad1.x)
                + "   Cross " + bit(gamepad1.a)
                + "   Triangle " + bit(gamepad1.y)
                + "   L1 " + bit(gamepad1.left_bumper)
                + "   R1 " + bit(gamepad1.right_bumper));
        telemetry.addData("Triggers", "L2 " + fmt(gamepad1.left_trigger)
                + "   R2 " + fmt(gamepad1.right_trigger));
        telemetry.addData("Stick L", "X " + fmt(gamepad1.left_stick_x)
                + "   Y " + fmt(gamepad1.left_stick_y));
        telemetry.addData("D-pad", dpadText());

        // --------------------------- devices ----------------------------
        telemetry.addLine("-- DEVICES --");
        telemetry.addData(NAME_INTAKE_MOTOR, ok(NAME_INTAKE_MOTOR));
        telemetry.addData(NAME_INTAKE_RIGHT, ok(NAME_INTAKE_RIGHT));
        telemetry.addData(NAME_INTAKE_LEFT, ok(NAME_INTAKE_LEFT));
        telemetry.addData(NAME_FLYWHEEL, ok(NAME_FLYWHEEL));
        telemetry.addData(NAME_TURRET, ok(NAME_TURRET));
        telemetry.addData(NAME_TRANSFER, ok(NAME_TRANSFER));
        telemetry.addData(NAME_LAUNCH_RIGHT, ok(NAME_LAUNCH_RIGHT));
        telemetry.addData(NAME_LAUNCH_LEFT, ok(NAME_LAUNCH_LEFT));
        telemetry.addData(NAME_FRONT_LEFT, ok(NAME_FRONT_LEFT));
        telemetry.addData(NAME_FRONT_RIGHT, ok(NAME_FRONT_RIGHT));
        telemetry.addData(NAME_BACK_LEFT, ok(NAME_BACK_LEFT));
        telemetry.addData(NAME_BACK_RIGHT, ok(NAME_BACK_RIGHT));
        telemetry.addData(NAME_IMU, ok(NAME_IMU));
    }

    /** "FIELD  12 deg", or ROBOT-centric with the reason, plus SLOW when on. */
    private String driveModeText() {
        String text;
        if (!imuReady) {
            text = "ROBOT-centric (IMU " + imuStatus + ")";
        } else if (!fieldCentric) {
            text = "ROBOT-centric (switched, "
                    + (DRIVE_ON_GAMEPAD1 ? "Share" : "D-pad right") + ")";
        } else {
            text = "FIELD  " + Math.round(Math.toDegrees(headingRad)) + " deg";
        }
        return text + (slowMode ? "  SLOW" : "");
    }

    private String intakeStateText() {
        if (intakeReversing) return "REVERSE";
        return intakeOn ? "ON" : "OFF";
    }

    private String crType(CRServo cr, Servo servo) {
        if (cr != null) return "CR servo";
        if (servo != null) return "Servo (pos)";
        return "MISSING";
    }

    private String ok(String deviceName) {
        return missing.contains(deviceName) ? "MISSING" : "OK";
    }

    private String turretLimitText() {
        if (!TURRET_SOFT_LIMITS) return "disabled";
        if (turretPos <= TURRET_MIN_TICKS) return "MIN";
        if (turretPos >= TURRET_MAX_TICKS) return "MAX";
        return "no";
    }

    private static String bit(boolean value) {
        return value ? "1" : "0";
    }

    private String dpadText() {
        String text = "";
        if (gamepad1.dpad_up) text += "UP ";
        if (gamepad1.dpad_down) text += "DOWN ";
        if (gamepad1.dpad_left) text += "LEFT ";
        if (gamepad1.dpad_right) text += "RIGHT ";
        return text.isEmpty() ? "none" : text.trim();
    }

    /* ========================================================================
     *  HELPERS
     * ====================================================================== */
    private <T extends HardwareDevice> T tryGet(Class<? extends T> type, String name) {
        try {
            return hardwareMap.get(type, name);
        } catch (Exception e) {
            return null;
        }
    }

    private <T extends HardwareDevice> T safeGet(Class<? extends T> type, String name) {
        T device = tryGet(type, name);
        if (device == null) missing.add(name);
        return device;
    }

    private static void initDriveMotor(DcMotor motor, boolean reversed) {
        if (motor == null) return;
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setDirection(reversed
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD);
        motor.setPower(0.0);
    }

    /** Sets all four wheels; a missing motor is skipped so the others still run. */
    private void setDrivePowers(double fl, double fr, double bl, double br) {
        flPower = fl;
        frPower = fr;
        blPower = bl;
        brPower = br;
        if (frontLeft  != null) frontLeft.setPower(fl);
        if (frontRight != null) frontRight.setPower(fr);
        if (backLeft   != null) backLeft.setPower(bl);
        if (backRight  != null) backRight.setPower(br);
    }

    /** Drives a continuous-rotation servo whether it is configured as CRServo or Servo. */
    private static void setContinuousPower(CRServo cr, Servo servo, double power) {
        double p = clamp(power, -1.0, 1.0);
        if (cr != null) {
            cr.setPower(p);
        } else if (servo != null) {
            servo.setPosition(0.5 + 0.5 * p);   // 0.5 = stopped, 0.0 / 1.0 = full speed
        }
    }

    private static void setContinuousReversed(CRServo cr, Servo servo, boolean reversed) {
        if (cr != null) {
            cr.setDirection(reversed
                    ? DcMotorSimple.Direction.REVERSE
                    : DcMotorSimple.Direction.FORWARD);
        } else if (servo != null) {
            servo.setDirection(reversed
                    ? Servo.Direction.REVERSE
                    : Servo.Direction.FORWARD);
        }
    }

    private static double clamp(double value, double lo, double hi) {
        return Math.max(lo, Math.min(hi, value));
    }

    private static double deadband(double value, double zone) {
        if (Math.abs(value) <= zone) return 0.0;
        double sign = (value < 0) ? -1.0 : 1.0;
        return sign * (Math.abs(value) - zone) / (1.0 - zone);
    }

    private static String fmt(double value) {
        return String.format(Locale.US, "%.2f", value);
    }
}
