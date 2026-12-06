# Calibrating the robot

The robot measures its own drive constants. One web page on the robot runs every measurement step, shows each value with where it came from, and saves results on the Control Hub the moment a step finishes. This replaces Pedro Pathing's AutoTune page and also measures what PathMaker needs.

## Opening the page

1. Deploy the app, connect the laptop to the robot's Wi-Fi, and open **http://192.168.43.1:8090**. The page is there whenever the robot app runs.
2. On the Driver Hub, choose **Calibrate** (TeleOp, group "calibration"), press INIT, then ▶. Steps run only while this OpMode runs.
3. Click **Run** on a step and follow the prompts. Before anything moves, the page waits for you to press **Start**. **Stop on the Driver Hub ends any step at once**; **Abort** on the page does the same.

You can close the page, reload it or open it on a second laptop at any time. Everything lives on the robot.

## The steps, in order

| # | Step | What happens | Space |
|---|---|---|---|
| 1 | Motor directions | Each wheel spins in turn; you say which way it turned | On blocks or on the floor |
| 2 | Odometry ports and directions | You push the robot one tile forward, then one tile to its left. Finds which OctoQuad port each pod is on and which way it counts. **Catches swapped pod cables** | 2 tiles, nothing powered |
| 3 | OctoQuad heading and offsets | You turn the robot by hand exactly 10 times, then push it; the robot then spins in place to find the pod offsets. **Run it twice**: the heading scale is marked "measured once" until two runs agree within 0.5 % | 1 tile around the robot |
| 4 | Pedro Foresight | 12 powered runs: top speed, coasting, braking, heading and position gains | About 8 ft ahead and to the left |
| 5 | PathMaker drive | Speed noise standing still; start-up power (kS) forward, sideways and turning; braking from speed with the motors braking | About 4 ft; every run stops at the distance limit you enter |
| 6 | Shooter tuning | Spin, step and feed the shooter from buttons on the page while you edit its gains; **Measure kS and kV** finds the feedforward by itself. The drive train stays off. Details: [SHOOTER-TUNING.md](SHOOTER-TUNING.md) | Keep hands and loose wires clear of the wheel |
| 7 | Pedro tests | Hold, line and curve tests to check the result | As for step 4 |

Run them in this order the first time; later you can rerun any single step. Step 2 tells you if the ports changed. Step 3 must then be run again, because the offsets depend on the ports.

## Where values come from

Every value has three layers:

1. **Measured**: saved on the Control Hub in `/sdcard/FIRST/settings/calibration.json`, the moment a step finishes or you edit a value on the page. It survives app restarts and redeploys, and keeps the last 5 measurements of each value.
2. **Committed**: in git. For the drive, odometry and PathMaker values that is `calibration/RobotCalibration.java`; for the shooter it is the block between BEGIN and END in `configuration/ShooterConfig.java`.
3. **Default**: in `CalibrationKeys.java`. Defaults are safe, not good. Pedro's gains default to zero, and PathMaker's numbers are guesses: run every step before the first autonomous. TeleOp drives by hand and works without calibration, once steps 1 to 3 are done.

**Whichever changed last wins.**

- A measured value is used instead of the committed one. Measuring is newer than what is in git.
- But if someone changes a committed value in Java and deploys, that change is newer: at the next start the robot drops the measured value of that one key and uses the Java value. The page then lists what changed in a blue note under **All values**. The file remembers the committed values it saw at the last start, which is how the robot can tell.
- Values nobody changed in Java keep their measured value across deploys.

So "I edited the Java file, why does the robot ignore it?" can't happen any more, and neither can "I deployed and lost my measurements". The rule starts working at the first start after this version is installed: that start only records the Java values.

The **All values** table shows all three layers for every value and which file its committed value lives in. Use **Edit** to type a value in (it counts as measured) and **Revert** to forget the measured value.

## Keeping the values in git

The file on the Control Hub belongs to that one robot. After a calibration session, at the bottom of the page under **Keep the values in git**:

1. **Drive, odometry, PathMaker:** open "Java for RobotCalibration.java", click **Copy** and replace the whole file in Android Studio (or download it with **Export Java**).
2. **Shooter:** open "Java for ShooterConfig.java", click **Copy**, and in `ShooterConfig.java` replace everything from the `BEGIN calibration page values` line to the `END` line.
3. Commit. The next deploy changes nothing on this robot (the Java values now equal the measured ones), and another robot or a fresh Control Hub gets the same values.

**Download file** saves `calibration.json` itself, as a backup.

## For programmers

| File | Job |
|---|---|
| `calibration/Calibration.java` | The three layers, saving and loading the file, export |
| `calibration/CalibrationKeys.java` | Every value: id, group, label, unit, default |
| `calibration/RobotCalibration.java` | Committed values (generated by Export Java) |
| `configuration/ShooterConfig.java` | Committed shooter values. `Calibration.bind` ties each key to a field, keeps the field equal to the current value and takes the field's Java value as the committed one |
| `calibration/steps/ShooterTuner.java` | The shooter tuning step: buttons through `runner/Controls`, kS / kV fit |
| `calibration/CalibrationServer.java` | The web server (port 8090), started with the robot app via `@OnCreateEventLoop` |
| `calibration/CalibrateOpMode.java` | Runs the step the page asks for, on the OpMode thread |
| `calibration/runner/*` | The step runner. `Procedure` and `TuningOpMode` have the same calls as Pedro AutoTune's classes, so Pedro's procedures run unchanged |
| `calibration/steps/*` | The steps. Mecanum, OctoQuad, Foresight and Tests come from the Pedro Quickstart (BSD 3-Clause); AxesCheck and DriveCharacterization are ours |
| `assets/calibration/index.html` | The page: plain HTML and JavaScript with no outside files, because the robot's Wi-Fi has no internet |
| `pedro/Constants.java` | Builds Pedro's configuration from the calibration on every call |

A step reports a result with `result("name", value)`. If `"<step id>.name"` (or `name` itself) is a key in `CalibrationKeys`, the value is saved; otherwise it is only shown. To add a value, define it in `CalibrationKeys`, then read it with `Calibration.getDouble("id")` and the other getters.

Safety rules for new powered steps: wait for `waitForStart()` before powering anything; check `isStopRequested()` in every loop; stop at a distance limit and a time limit. The runner sets every motor's power to zero after each run, and whenever a step ends or fails.
