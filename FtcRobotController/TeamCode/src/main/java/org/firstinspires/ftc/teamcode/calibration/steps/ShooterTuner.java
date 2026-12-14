package org.firstinspires.ftc.teamcode.calibration.steps;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.calibration.Calibration;
import org.firstinspires.ftc.teamcode.calibration.runner.Controls;
import org.firstinspires.ftc.teamcode.calibration.runner.Procedure;
import org.firstinspires.ftc.teamcode.calibration.runner.TuningOpMode;
import org.firstinspires.ftc.teamcode.configuration.RobotConfig;
import org.firstinspires.ftc.teamcode.configuration.ShooterConfig;
import org.firstinspires.ftc.teamcode.hw.Shooter;

/**
 * Shooter tuning on the calibration page: spin, step and feed from buttons on the page, edit the
 * gains while the wheel runs, and measure kS and kV automatically. Every edited value is saved on
 * the Control Hub at once and used in the next loop. The drive train stays off.
 * The order to tune in is in docs/SHOOTER-PID.md, section 9.
 */
public class ShooterTuner extends Procedure {

    public ShooterTuner() {
        super("Shooter tuning", "Spin, step and feed the shooter from the page while you edit the gains.");
    }

    @Override
    public void run() throws InterruptedException {
        runOpMode(new Tune());
    }

    /** Powers for the kS / kV measurement, and how long each is held. */
    static final double[] FIT_POWERS = {0.4, 0.55, 0.7, 0.85};
    static final double SETTLE_S = 2.0, AVERAGE_S = 0.6;
    static final double FEED_S = 2.0;
    /** Below this the wheel "hardly turned" at the highest measuring power. Low enough for a slow test motor. */
    static final double MIN_FIT_RPM = 20;

    /** kS and kV from (rpm, power × volts / nominal volts) pairs: a straight-line fit. Pure, tested on a laptop. */
    static double[] fit(double[] rpm, double[] power) {
        int n = rpm.length;
        double mx = 0, my = 0;
        for (int i = 0; i < n; i++) { mx += rpm[i] / n; my += power[i] / n; }
        double sxy = 0, sxx = 0, syy = 0;
        for (int i = 0; i < n; i++) {
            sxy += (rpm[i] - mx) * (power[i] - my);
            sxx += (rpm[i] - mx) * (rpm[i] - mx);
            syy += (power[i] - my) * (power[i] - my);
        }
        double kV = sxy / sxx, kS = my - kV * mx;
        double r = sxy / Math.sqrt(sxx * syy);
        return new double[]{kS, kV, r};
    }

    private enum Mode { OFF, SPIN, FIXED, MEASURE }

    static final class Tune extends TuningOpMode<Void> {

        private Mode mode = Mode.OFF;
        private Shooter shooter;
        private boolean stepped = false;
        private double feedUntil = 0;
        private double stillSince = -1; // when the wheel last came to rest with the shooter off
        // kS / kV measurement
        private int fitIndex;
        private double fitStart, fitSumRpm, fitSumPower;
        private int fitCount;
        private final double[] fitRpm = new double[FIT_POWERS.length], fitPower = new double[FIT_POWERS.length];
        private double[] fitResult = null;
        private String message = "Press Spin, or Measure kS and kV first.";

        Tune() {
            super("Shooter tuning",
                    "The wheel spins when you press a button below. Keep hands and loose wires clear.\n"
                            + "Edit a value and it is saved and used at once. Gamepad 1 works too: A spin, B off, "
                            + "Y fixed power, X step, left trigger feed.\nPress Finish when you are done.", true);
        }

        @Override
        protected Void runTuningOpMode() throws InterruptedException {
            DcMotorEx motor = hardwareMap.get(DcMotorEx.class, RobotConfig.Hardware.shooterMotorName);
            DcMotorEx intake = hardwareMap.tryGet(DcMotorEx.class, RobotConfig.Hardware.intakeMotorName);
            shooter = new Shooter(hardwareMap, motor);
            setCharts(new String[]{"target rpm", "ramp rpm", "measured rpm"},
                    new String[]{"power", "feedforward", "P term", "I term"});
            waitForStart();

            long t0 = System.nanoTime();
            while (opModeIsActive()) {
                double now = (System.nanoTime() - t0) / 1e9;
                String c;
                while ((c = nextControl()) != null) press(c, now);
                if (gamepad1 != null) {
                    if (gamepad1.aWasPressed()) press("spin", now);
                    if (gamepad1.bWasPressed()) press("off", now);
                    if (gamepad1.yWasPressed()) press("fixed", now);
                    if (gamepad1.xWasPressed()) press("step", now);
                }
                boolean feeding = now < feedUntil || (gamepad1 != null && gamepad1.left_trigger > 0.5);
                if (intake != null) intake.setPower(feeding ? ShooterConfig.tuningFeedPower : 0);

                switch (mode) {
                    case SPIN:
                        shooter.setTargetRpm(ShooterConfig.tuningTargetRpm - (stepped ? ShooterConfig.tuningStepRpm : 0));
                        break;
                    case FIXED:
                        shooter.setOpenLoopPower(ShooterConfig.tuningOpenLoopPower);
                        break;
                    case MEASURE:
                        measure(shooter, now);
                        break;
                    default:
                        shooter.stop();
                }
                shooter.update();
                // The charts pause while the wheel stands still with the shooter off (after it has coasted down).
                boolean still = mode == Mode.OFF && !feeding && Math.abs(shooter.getMeasuredRpm()) < 1;
                if (!still) stillSince = -1;
                else if (stillSince < 0) stillSince = now;
                setRecording(!still || now - stillSince < 1.0);
                publish(shooter, intake != null, feeding);
                sleep(ShooterConfig.tuningExtraLoopDelayMs); // imitates the full robot's loop
            }
            shooter.stop();
            shooter.update();
            if (intake != null) intake.setPower(0);
            return null;
        }

        private void press(String id, double now) {
            // A new start forgets an earlier encoder fault, so a fixed setting doesn't need a restart.
            if (id.equals("spin") || id.equals("fixed") || id.equals("measure")) shooter.clearFault();
            switch (id) {
                case "spin": mode = Mode.SPIN; stepped = false; message = "Spinning with speed control."; break;
                case "off": mode = Mode.OFF; message = "Off: the wheel coasts down."; break;
                case "fixed": mode = Mode.FIXED; message = "Fixed power, no speed control. kV estimate shown below."; break;
                case "step":
                    if (mode == Mode.SPIN) {
                        stepped = !stepped;
                        message = stepped ? "Stepped down " + (int) ShooterConfig.tuningStepRpm + " RPM. Press Step again to go back up."
                                : "Back at the target.";
                    }
                    break;
                case "up": setTarget(ShooterConfig.tuningTargetRpm + ShooterConfig.tuningStepRpm); break;
                case "down": setTarget(Math.max(0, ShooterConfig.tuningTargetRpm - ShooterConfig.tuningStepRpm)); break;
                case "feed": feedUntil = now + FEED_S; break;
                case "measure":
                    mode = Mode.MEASURE;
                    fitIndex = 0;
                    fitResult = null;
                    startFitPoint(now);
                    break;
                case "saveFit":
                    if (fitResult != null) {
                        Calibration.setMeasured("shooter.kS", round(fitResult[0], 4));
                        Calibration.setMeasured("shooter.kV", round(fitResult[1], 9));
                        message = "Saved kS and kV.";
                        fitResult = null;
                    }
                    break;
                default:
                    break;
            }
        }

        private static void setTarget(double rpm) {
            Calibration.setMeasured("shooter.tuningTargetRpm", rpm);
        }

        private void startFitPoint(double now) {
            fitStart = now;
            fitSumRpm = fitSumPower = 0;
            fitCount = 0;
            message = String.format("Measuring kS and kV: power %.2f (%d of %d).", FIT_POWERS[fitIndex],
                    fitIndex + 1, FIT_POWERS.length);
        }

        private void measure(Shooter shooter, double now) {
            shooter.setOpenLoopPower(FIT_POWERS[fitIndex]);
            double t = now - fitStart;
            if (t > SETTLE_S) {
                // The power that reaches the motor, scaled to the nominal battery like kS and kV are.
                fitSumRpm += shooter.getMeasuredRpm();
                fitSumPower += shooter.getPower() * shooter.getBatteryVolts() / ShooterConfig.nominalVolts;
                fitCount++;
            }
            if (t < SETTLE_S + AVERAGE_S || fitCount == 0) return;
            fitRpm[fitIndex] = fitSumRpm / fitCount;
            fitPower[fitIndex] = fitSumPower / fitCount;
            if (++fitIndex < FIT_POWERS.length) {
                startFitPoint(now);
                return;
            }
            mode = Mode.OFF;
            int last = FIT_POWERS.length - 1;
            if (fitRpm[last] < MIN_FIT_RPM || fitRpm[last] <= fitRpm[0]) {
                message = String.format("The wheel hardly turned (%.0f RPM at power %.2f). Check the motor, the encoder, "
                        + "its channel and \"Encoder counts per turn\".", fitRpm[last], FIT_POWERS[last]);
                return;
            }
            double[] f = fit(fitRpm, fitPower);
            if (f[2] < 0.99) {
                message = String.format("The points don't lie on a line (r = %.3f). Is the wheel rubbing? Try again.", f[2]);
                return;
            }
            fitResult = f;
            message = String.format("Measured kS = %.4f, kV = %.3g (now %.4f, %.3g). Save them if they look right.",
                    f[0], f[1], ShooterConfig.kS, ShooterConfig.kV);
        }

        private void publish(Shooter shooter, boolean hasIntake, boolean feeding) {
            telemetry.addData("target rpm", shooter.getTargetRpm());
            telemetry.addData("ramp rpm", shooter.getRampedTargetRpm());
            telemetry.addData("measured rpm", shooter.getMeasuredRpm());
            telemetry.addData("error rpm", shooter.isOn() ? shooter.getTargetRpm() - shooter.getMeasuredRpm() : 0);
            telemetry.addData("power", shooter.getPower());
            telemetry.addData("feedforward", shooter.getFeedforwardTerm());
            telemetry.addData("P term", shooter.getProportionalTerm());
            telemetry.addData("I term", shooter.getIntegralTerm());
            telemetry.addData("ready", shooter.isAtSpeed() ? "yes" : "no");
            telemetry.addData("shots", shooter.getShotCount());
            telemetry.addData("last dip rpm", shooter.getLastDipRpm());
            telemetry.addData("last recovery ms", shooter.getLastRecoveryMs());
            telemetry.addData("battery V", shooter.getBatteryVolts());
            telemetry.addData("loop ms", shooter.getLoopMs());
            telemetry.addData("encoder counts", shooter.readEncoderCounts());
            if (mode == Mode.FIXED && shooter.getMeasuredRpm() > MIN_FIT_RPM) {
                double scaled = shooter.getPower() * shooter.getBatteryVolts() / ShooterConfig.nominalVolts;
                telemetry.addData("kV estimate x1000", (scaled - ShooterConfig.kS) / shooter.getMeasuredRpm() * 1000);
            }
            if (shooter.getFault() != null) telemetry.addData("FAULT", shooter.getFault());
            telemetry.update();

            Controls c = new Controls()
                    .status((shooter.getFault() != null ? "FAULT: " + shooter.getFault()
                            + ". Speed control is off. Fix the setting, then press Spin again. " : "")
                            + message + (feeding ? " Feeding." : ""))
                    .button("spin", "Spin", mode != Mode.MEASURE, true)
                    .button("off", "Off", true, false)
                    .button("step", stepped ? "Step back up" : "Step −" + (int) ShooterConfig.tuningStepRpm, mode == Mode.SPIN, false)
                    .button("down", "Target −" + (int) ShooterConfig.tuningStepRpm, true, false)
                    .button("up", "Target +" + (int) ShooterConfig.tuningStepRpm, true, false)
                    .button("feed", "Feed " + (int) FEED_S + " s", hasIntake, false)
                    .button("fixed", "Fixed power", mode != Mode.MEASURE, false)
                    .button("measure", "Measure kS and kV", mode != Mode.MEASURE, false);
            if (fitResult != null) {
                c.button("saveFit", String.format("Save kS %.4f, kV %.3g", fitResult[0], fitResult[1]), true, true);
            }
            c.keys("shooter.tuningTargetRpm", "shooter.kP", "shooter.kI", "shooter.kD", "shooter.kS", "shooter.kV",
                    "shooter.targetRampRpmPerS", "shooter.tuningStepRpm", "shooter.tuningOpenLoopPower", "shooter.tuningFeedPower");
            setControls(c);
        }

        private static double round(double v, int digits) {
            double scale = Math.pow(10, digits - Math.ceil(Math.log10(Math.abs(v) + 1e-30)));
            return Math.round(v * scale) / scale;
        }
    }
}
