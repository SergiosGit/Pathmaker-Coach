package org.firstinspires.ftc.teamcode.calibration;

import static org.firstinspires.ftc.teamcode.calibration.Calibration.bind;
import static org.firstinspires.ftc.teamcode.calibration.Calibration.define;

import org.firstinspires.ftc.teamcode.configuration.ShooterConfig;

/**
 * Every calibrated value, its group on the web page, and its default. Defaults are chosen to be
 * safe on an untuned robot: Pedro's controller gains are zero, so Pedro cannot drive a path or
 * hold a position until its group is calibrated (the bay-b bot's Drive test then drives by hand).
 *
 * The ids of Pedro's values match the names its tuning procedures report, so a procedure's
 * results land here without translation.
 */
final class CalibrationKeys {

    static final String ROBOT = "Robot";
    static final String DRIVETRAIN = "Drivetrain motors";
    static final String ODOMETRY = "Odometry (OctoQuad)";
    static final String FORESIGHT = "Pedro Foresight";
    static final String PATHMAKER = "PathMaker drive";
    static final String SHOOTER_CONTROL = "Shooter control";
    static final String SHOOTER_SPEEDS = "Shooter speeds";
    static final String SHOOTER_HARDWARE = "Shooter hardware";

    private CalibrationKeys() { }

    static void defineAll() {
        define(ROBOT, "robot.motorRpm", "Drive motor free speed", "rpm", 312.0,
                "From the motor's data sheet. Only used to estimate defaults.");
        define(ROBOT, "robot.wheelDiameterIn", "Drive wheel diameter", "in", 4.09,
                "goBILDA 104 mm mecanum = 4.09 in. Only used to estimate defaults.");

        define(DRIVETRAIN, "mecanum.frontLeftName", "Front left motor name", "", "front_left", "Name in the robot configuration");
        define(DRIVETRAIN, "mecanum.frontRightName", "Front right motor name", "", "front_right", "Name in the robot configuration");
        define(DRIVETRAIN, "mecanum.backLeftName", "Back left motor name", "", "back_left", "Name in the robot configuration");
        define(DRIVETRAIN, "mecanum.backRightName", "Back right motor name", "", "back_right", "Name in the robot configuration");
        define(DRIVETRAIN, "mecanum.frontLeftDirection", "Front left direction", "", "REVERSE", "FORWARD or REVERSE");
        define(DRIVETRAIN, "mecanum.frontRightDirection", "Front right direction", "", "FORWARD", "FORWARD or REVERSE");
        define(DRIVETRAIN, "mecanum.backLeftDirection", "Back left direction", "", "REVERSE", "FORWARD or REVERSE");
        define(DRIVETRAIN, "mecanum.backRightDirection", "Back right direction", "", "FORWARD", "FORWARD or REVERSE");

        define(ODOMETRY, "octoquad.name", "OctoQuad name", "", "octoquad", "Name in the robot configuration");
        define(ODOMETRY, "octoquad.xPodPort", "Forward pod port", "", 0, "OctoQuad port of the pod that rolls when the robot drives forward");
        define(ODOMETRY, "octoquad.yPodPort", "Strafe pod port", "", 1, "OctoQuad port of the pod that rolls when the robot strafes");
        define(ODOMETRY, "octoquad.xPodDirection", "Forward pod direction", "", "FORWARD", "FORWARD or REVERSE: forward motion must count up");
        define(ODOMETRY, "octoquad.yPodDirection", "Strafe pod direction", "", "FORWARD", "FORWARD or REVERSE: motion to the left must count up");
        define(ODOMETRY, "octoquad.ticksPerUnit", "Pod ticks per inch", "ticks/in", 505.316944406,
                "goBILDA four-bar pod = 505.3, swing-arm pod = 336.9");
        define(ODOMETRY, "octoquad.xPodOffset", "Forward pod offset", "in", 0.0, "Measured by the OctoQuad step");
        define(ODOMETRY, "octoquad.yPodOffset", "Strafe pod offset", "in", 0.0, "Measured by the OctoQuad step");
        define(ODOMETRY, "octoquad.headingScalar", "Heading scale", "", 1.0, 0.005,
                "Corrects the OctoQuad gyro. Two runs must agree within 0.5%");
        define(ODOMETRY, "octoquad.i2cRecoveryMode", "I2C recovery mode", "", "MODE_1_PERIPH_RST_ON_FRAME_ERR", "Leave as is");

        for (String id : new String[]{"mecanum.frontLeftDirection", "mecanum.frontRightDirection",
                "mecanum.backLeftDirection", "mecanum.backRightDirection",
                "octoquad.xPodDirection", "octoquad.yPodDirection"}) {
            Calibration.choices(id, "FORWARD", "REVERSE");
        }
        Calibration.choices("octoquad.i2cRecoveryMode", "NONE", "MODE_1_PERIPH_RST_ON_FRAME_ERR",
                "MODE_2_M1_PLUS_SCL_IDLE_ONESHOT_TGL");

        define(FORESIGHT, "foresight.maxAchievableForwardVelocity", "Top speed forward", "in/s", 55.0, "Full power, measured");
        define(FORESIGHT, "foresight.maxAchievableStrafeVelocity", "Top speed strafing", "in/s", 45.0, "Full power, measured");
        define(FORESIGHT, "foresight.naturalForwardDeceleration", "Coasting deceleration forward", "in/s²", 40.0, "Power off, measured");
        define(FORESIGHT, "foresight.naturalStrafeDeceleration", "Coasting deceleration strafing", "in/s²", 50.0, "Power off, measured");
        define(FORESIGHT, "foresight.headingBrakingLinearCoefficient", "Heading braking, linear", "", 0.0, "Turn stopping model");
        define(FORESIGHT, "foresight.headingBrakingQuadraticCoefficient", "Heading braking, quadratic", "", 0.0, "Turn stopping model");
        define(FORESIGHT, "foresight.heading kP", "Heading kP", "", 0.0, "Heading controller gain");
        define(FORESIGHT, "foresight.forwardBrakingLinearCoefficient", "Forward braking, linear", "", 0.0, "Stopping distance model");
        define(FORESIGHT, "foresight.forwardBrakingQuadraticCoefficient", "Forward braking, quadratic", "", 0.0, "Stopping distance model");
        define(FORESIGHT, "foresight.strafeBrakingLinearCoefficient", "Strafe braking, linear", "", 0.0, "Stopping distance model");
        define(FORESIGHT, "foresight.strafeBrakingQuadraticCoefficient", "Strafe braking, quadratic", "", 0.0, "Stopping distance model");
        define(FORESIGHT, "foresight.forwardTranslational Primary kP", "Forward kP, far from path", "", 0.0, "Used above 2.5 in of error");
        define(FORESIGHT, "foresight.forwardTranslational Secondary kP", "Forward kP, near path", "", 0.0, "Used below 2.5 in of error");
        define(FORESIGHT, "foresight.strafeTranslational Primary kP", "Strafe kP, far from path", "", 0.0, "Used above 2.5 in of error");
        define(FORESIGHT, "foresight.strafeTranslational Secondary kP", "Strafe kP, near path", "", 0.0, "Used below 2.5 in of error");
        define(FORESIGHT, "foresight.coast kV", "Coast kV", "", 0.0, "Speed feedback while coasting");
        define(FORESIGHT, "foresight.brake kV", "Brake kV", "", 0.0, "Speed feedback while braking");

        define(PATHMAKER, "pathmaker.kSForward", "Start-up power forward (kS)", "power", 0.08, "Smallest power that starts the robot moving");
        define(PATHMAKER, "pathmaker.kSStrafe", "Start-up power strafing (kS)", "power", 0.12, "Smallest power that starts the robot moving");
        define(PATHMAKER, "pathmaker.kSTurn", "Start-up power turning (kS)", "power", 0.08, "Smallest power that starts the robot turning");
        define(PATHMAKER, "pathmaker.brakeDecelForward", "Braking deceleration forward", "in/s²", 80.0, "Power off, motors braking");
        define(PATHMAKER, "pathmaker.brakeDecelStrafe", "Braking deceleration strafing", "in/s²", 100.0, "Power off, motors braking");
        define(PATHMAKER, "pathmaker.maxTurnSpeed", "Top turning speed", "deg/s", 300.0, "Full power, measured");
        define(PATHMAKER, "pathmaker.brakeDecelTurn", "Braking deceleration turning", "deg/s²", 600.0, "Power off, motors braking");
        define(PATHMAKER, "pathmaker.stillNoiseXY", "Speed noise standing still", "in/s", 0.3, "Below this the robot counts as stopped");
        define(PATHMAKER, "pathmaker.stillNoiseTurn", "Turn speed noise standing still", "deg/s", 1.0, "Below this the robot counts as stopped");

        // Shooter: these live in ShooterConfig's fields. Committed = the value written in
        // ShooterConfig.java; default = the starting value from the simulation (docs/SHOOTER-PID.md).
        Class<?> sc = ShooterConfig.class;
        bind(SHOOTER_CONTROL, "shooter.kS", "Friction power (kS)", "power", 0.03, sc, "kS", "Power that just overcomes friction. Measured by \"Measure kS and kV\"");
        bind(SHOOTER_CONTROL, "shooter.kV", "Power per RPM (kV)", "power/rpm", 1.0 / 6000, sc, "kV", "Power needed per RPM to hold a speed. Measured by \"Measure kS and kV\"");
        bind(SHOOTER_CONTROL, "shooter.kP", "Proportional gain (kP)", "power/rpm", 0.002, sc, "kP", "Power added per RPM of error. Raise until quick, lower if it rings");
        bind(SHOOTER_CONTROL, "shooter.kI", "Integral gain (kI)", "power/(rpm·s)", 0.0006, sc, "kI", "Removes a steady error. Lower if the speed swings slowly");
        bind(SHOOTER_CONTROL, "shooter.kD", "Derivative gain (kD)", "power·s/rpm", 0.0, sc, "kD", "Leave at 0 unless experimenting");
        bind(SHOOTER_CONTROL, "shooter.iZoneRpm", "Integral zone", "rpm", 300.0, sc, "iZoneRpm", "Only integrate when closer than this to the target");
        bind(SHOOTER_CONTROL, "shooter.iMaxPower", "Integral limit", "power", 0.15, sc, "iMaxPower", "The most power the integral may add");
        bind(SHOOTER_CONTROL, "shooter.derivativeFilterAlpha", "Derivative filter", "", 0.3, sc, "derivativeFilterAlpha", "0 to 1, smaller is smoother but slower");
        bind(SHOOTER_CONTROL, "shooter.nominalVolts", "Nominal battery voltage", "V", 12.0, sc, "nominalVolts", "Battery voltage that kS and kV refer to");
        bind(SHOOTER_CONTROL, "shooter.atSpeedToleranceRpm", "Ready tolerance", "rpm", 100.0, sc, "atSpeedToleranceRpm", "How close to the target counts as ready");
        bind(SHOOTER_CONTROL, "shooter.atSpeedHoldMs", "Ready hold time", "ms", 60.0, sc, "atSpeedHoldMs", "Must stay within the tolerance this long");
        bind(SHOOTER_CONTROL, "shooter.shotDipRpm", "Shot detection dip", "rpm", 150.0, sc, "shotDipRpm", "A sudden drop this big counts as a shot");
        bind(SHOOTER_CONTROL, "shooter.targetRampRpmPerS", "Target ramp", "rpm/s", 0.0, sc, "targetRampRpmPerS", "How fast a new target is raised. 0 = jump at once. Less overshoot on spin-up");

        bind(SHOOTER_SPEEDS, "shooter.presetLowRpm", "Preset low (gamepad 2 X)", "rpm", 4000.0, sc, "presetLowRpm", "Find by test shooting");
        bind(SHOOTER_SPEEDS, "shooter.presetMidRpm", "Preset mid (gamepad 2 Y)", "rpm", 4500.0, sc, "presetMidRpm", "Find by test shooting");
        bind(SHOOTER_SPEEDS, "shooter.presetHighRpm", "Preset high (gamepad 2 A)", "rpm", 5000.0, sc, "presetHighRpm", "Find by test shooting");
        bind(SHOOTER_SPEEDS, "shooter.autoTargetRpm", "Autonomous speed", "rpm", 4500.0, sc, "autoTargetRpm", "Used by the routes in auto/Routes");
        bind(SHOOTER_SPEEDS, "shooter.dpadStepRpm", "Dpad step", "rpm", 100.0, sc, "dpadStepRpm", "Gamepad 2 dpad up / down");
        bind(SHOOTER_SPEEDS, "shooter.idleFraction", "Idle fraction", "", 0.5, sc, "idleFraction", "TeleOp: part of the target while the right trigger is released");
        bind(SHOOTER_SPEEDS, "shooter.feedWithinRpm", "Feed window", "rpm", 200.0, sc, "feedWithinRpm", "Right trigger opens the servo once this close to the target");
        bind(SHOOTER_SPEEDS, "shooter.reversePower", "Reverse power", "power", -0.25, sc, "reversePower", "Gamepad 2 B, to clear a jam");
        bind(SHOOTER_SPEEDS, "shooter.gateIntakeOnSpeed", "Intake waits for speed", "", false, sc, "gateIntakeOnSpeed", "true: TeleOp intake feeds only when the wheel is ready");
        bind(SHOOTER_SPEEDS, "shooter.tuningTargetRpm", "Tuning target", "rpm", 4500.0, sc, "tuningTargetRpm", "Speed for Spin on the tuning step");
        bind(SHOOTER_SPEEDS, "shooter.tuningOpenLoopPower", "Tuning fixed power", "power", 0.7, sc, "tuningOpenLoopPower", "Power for Fixed power on the tuning step");
        bind(SHOOTER_SPEEDS, "shooter.tuningFeedPower", "Tuning feed power", "power", 0.7, sc, "tuningFeedPower", "Intake power for Feed on the tuning step");
        bind(SHOOTER_SPEEDS, "shooter.tuningStepRpm", "Tuning step size", "rpm", 500.0, sc, "tuningStepRpm", "Size of Step and Target −/+ on the tuning step. About a tenth of the target");

        bind(SHOOTER_HARDWARE, "shooter.encoderChannel", "Encoder channel", "", 2, sc, "encoderChannel", "OctoQuad channel of the Through Bore encoder");
        bind(SHOOTER_HARDWARE, "shooter.reverseMotor", "Reverse motor", "", false, sc, "reverseMotor", "true if the wheel spins the wrong way. Applies when the shooter starts");
        bind(SHOOTER_HARDWARE, "shooter.reverseEncoder", "Reverse encoder", "", false, sc, "reverseEncoder", "true if the measured speed is negative. Applies when the shooter starts");
        bind(SHOOTER_HARDWARE, "shooter.velocityWindowMs", "Speed window", "ms", 20, sc, "velocityWindowMs", "OctoQuad counts encoder steps for this long");
        bind(SHOOTER_HARDWARE, "shooter.encoderCountsPerRev", "Encoder counts per turn", "counts", 8192.0, sc, "encoderCountsPerRev", "Counts per turn of the wheel. Through Bore: 8192");
        bind(SHOOTER_HARDWARE, "shooter.maxPlausibleRpm", "Highest believable speed", "rpm", 7500.0, sc, "maxPlausibleRpm", "Faster readings are thrown away as bad reads. A bit above the motor's free speed");
        bind(SHOOTER_HARDWARE, "shooter.faultBelowRpm", "Encoder fault below", "rpm", 100.0, sc, "faultBelowRpm", "More than 0.3 power for a second but slower than this = encoder fault, shooter stops");
    }
}
