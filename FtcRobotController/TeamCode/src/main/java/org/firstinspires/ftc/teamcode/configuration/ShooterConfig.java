package org.firstinspires.ftc.teamcode.configuration;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Every shooter number, all in one place. Tune them on the calibration page
 * (Calibrate OpMode, then http://192.168.43.1:8090, step "Shooter tuning"); the order to tune in
 * is in docs/SHOOTER-PID.md.
 *
 * Where the values come from:
 * - The block between BEGIN and END is what is committed in git. The calibration page shows these
 *   values as "committed" and copies a new block with Copy, to replace this one.
 * - Values changed on the page are saved on the Control Hub and used instead, until this file
 *   changes: whichever was changed last wins (see docs/CALIBRATION.md).
 * - Panels can still change them live, but Panels changes are lost when the app restarts and are
 *   not saved.
 */
@Configurable
public class ShooterConfig {

    // ===== BEGIN calibration page values (defaults, not yet measured on the bay-b bot) =====
    // Copied from the calibration page (Copy on the page, or /api/export/shooter).
    // To update: replace everything from BEGIN to END with a new copy.

    // ---- Shooter control
    public static double kS = 0.03;  // power. Power that just overcomes friction. Measured by "Measure kS and kV"
    public static double kV = 1.0 / 6000;  // power/rpm. Power needed per RPM to hold a speed. Measured by "Measure kS and kV"
    public static double kP = 0.002;  // power/rpm. Power added per RPM of error. Raise until quick, lower if it rings
    public static double kI = 0.0006;  // power/(rpm·s). Removes a steady error. Lower if the speed swings slowly
    public static double kD = 0.0;  // power·s/rpm. Leave at 0 unless experimenting
    public static double iZoneRpm = 300.0;  // rpm. Only integrate when closer than this to the target
    public static double iMaxPower = 0.15;  // power. The most power the integral may add
    public static double derivativeFilterAlpha = 0.3;  // 0 to 1, smaller is smoother but slower
    public static double nominalVolts = 12.0;  // V. Battery voltage that kS and kV refer to
    public static double atSpeedToleranceRpm = 100.0;  // rpm. How close to the target counts as ready
    public static double atSpeedHoldMs = 60.0;  // ms. Must stay within the tolerance this long
    public static double shotDipRpm = 150.0;  // rpm. A sudden drop this big counts as a shot
    public static double targetRampRpmPerS = 3000.0;  // rpm/s. How fast a new target is raised. 0 = jump at once. Less overshoot on spin-up

    // ---- Shooter speeds
    public static double presetLowRpm = 4000.0;  // rpm. Find by test shooting
    public static double presetMidRpm = 4500.0;  // rpm. Find by test shooting
    public static double presetHighRpm = 5000.0;  // rpm. Find by test shooting
    public static double autoTargetRpm = 4500.0;  // rpm. Used by the routes in auto/Routes
    public static double dpadStepRpm = 100.0;  // rpm. Gamepad 2 dpad up / down
    public static double idleFraction = 0.5;  // TeleOp: part of the target while the right trigger is released
    public static double feedWithinRpm = 200.0;  // rpm. Right trigger opens the servo once this close to the target
    public static double reversePower = -0.25;  // power. Gamepad 2 B, to clear a jam
    public static boolean gateIntakeOnSpeed = false;  // true: TeleOp intake feeds only when the wheel is ready
    public static double tuningTargetRpm = 4500.0;  // rpm. Speed for Spin on the tuning step
    public static double tuningOpenLoopPower = 0.7;  // power. Power for Fixed power on the tuning step
    public static double tuningFeedPower = 0.7;  // power. Intake power for Feed on the tuning step
    public static double tuningStepRpm = 500.0;  // rpm. Size of Step and Target −/+ on the tuning step. About a tenth of the target

    // ---- Shooter hardware
    public static int encoderChannel = 2;  // OctoQuad channel of the Through Bore encoder
    public static boolean reverseMotor = false;  // true if the wheel spins the wrong way. Applies when the shooter starts
    public static boolean reverseEncoder = false;  // true if the measured speed is negative. Applies when the shooter starts
    public static int velocityWindowMs = 20;  // ms. OctoQuad counts encoder steps for this long
    public static double encoderCountsPerRev = 8192.0;  // counts. Counts per turn of the wheel. Through Bore: 8192
    public static double maxPlausibleRpm = 7500.0;  // rpm. Faster readings are thrown away as bad reads. A bit above the motor's free speed
    public static double faultBelowRpm = 100.0;  // rpm. More than 0.3 power for a second but slower than this = encoder fault, shooter stops
    // ===== END calibration page values =====

    // ---- Not on the calibration page
    public static String octoQuadName = "octoquad"; // name in the robot configuration
    public static double encoderFaultMs = 1000;     // power on but no speed for this long = fault
    public static double reverseMaxRpm = 500;       // never reverse the motor when faster than this
    public static int tuningExtraLoopDelayMs = 25;  // tuning step: imitates the 20-40 ms loop of the full robot

}
