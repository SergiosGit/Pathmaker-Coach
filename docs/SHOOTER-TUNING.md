# Tuning the shooter, step by step

This guide walks you through tuning the shooter on the calibration page, from a wheel that has
never spun to preset speeds you can shoot with. It takes about 30 minutes the first time.
Why the controller is built the way it is is explained in [SHOOTER-PID.md](SHOOTER-PID.md); you
don't need that to follow this guide.

## 1. What you are finding

Each loop, the shooter sets the motor power to the sum of four parts:

```
power = kS                        just enough to overcome friction
      + kV × target RPM           what it takes to hold that speed
      + kP × error                a push when the wheel is too slow, a brake when too fast
      + kI × error added up       removes a small error that would otherwise remain
                                  (error = target RPM − measured RPM)
```

The first two parts are the **feedforward**. They are measured, not guessed, and do most of the
work: with a good kS and kV the wheel already runs close to the right speed without any
feedback. kP and kI only fix what is left over: the dip after each ball, battery sag and
friction that changes as the robot warms up. Get kS and kV right first, and kP and kI are easy.

kS and kV are given for a 12 V battery (`nominalVolts`). The code scales them to the battery's
actual voltage, so a tired battery doesn't change the speed.

| Value | Measured by | Typical for our shooter (6000 RPM motor, no gearbox) |
|---|---|---|
| `kS` | Measure kS and kV | 0.03 to 0.15 |
| `kV` | Measure kS and kV | about 1/6000 = 0.00017 (1 ÷ kV ≈ the RPM at full power) |
| `kP` | you, with the step test | 0.001 to 0.005 |
| `kI` | you, by watching the error | 0.001 to 0.006 |
| `kD` | leave at 0 | 0 |

## 2. Before you start

- **Wiring.** The motor is `outtake_motor` in the robot configuration (`RobotConfig.Hardware.shooterMotorName`).
  The speed comes from the encoder plugged into **OctoQuad channel 2** (`Encoder channel`), not from
  the motor port. The OctoQuad is named `octoquad`.
- **Encoder counts per turn** (under All values, group Shooter hardware) must match what the
  encoder sends for **one turn of the wheel**. The REV Through Bore mounted on the wheel's shaft gives 8192.
  Anything else (another encoder, a belt or a gear between encoder and wheel) needs its own number,
  or every RPM on the page is off by that factor.
- **Safety.** The wheel spins as soon as you press a button. Keep hands, hair and loose wires clear,
  and keep balls out until step 7.
- **A charged battery** (over 12.5 V) for the kS and kV measurement.

**Open the page.** On the Driver Hub start **Calibrate** (INIT, then ▶). Connect a laptop or
phone to the robot's Wi-Fi and open <http://192.168.43.1:8090>. Click **Run** on **Shooter
tuning**, then **Start**.

**What you see:**

- **A status line** that says what the wheel is doing and what the last measurement found.
- **Buttons:** Spin, Off, Step, Target − / +, Feed 2 s, Fixed power, Measure kS and kV.
- **Value boxes:** the tuning target, the gains, the step size and the powers. Type a value and
  press Enter. It is saved on the Control Hub and used in the next loop, so you can change kP
  while the wheel runs. A green outline means it is saved.
- **Two charts.** The top one shows target and measured RPM. The bottom one shows the motor power
  and its parts: feedforward, P term and I term. The charts show a rolling window of fixed
  width, with the newest data at the right. **−** and **+** zoom out and in (2 s to 4 min). To go
  back in time, drag a chart sideways or move the **slider**. The page keeps the last few minutes
  of the run, also after it ends. Press **Live** to follow the newest data again. Point at a chart
  to read the values at that moment. The charts pause while the wheel stands still with the
  shooter off, and continue (after a small gap) when you press a button.
- **Live numbers** for the error, ready, shots, last dip, recovery time, battery, loop time and the
  raw encoder count.

Gamepad 1 works as well: A spin, B off, Y fixed power, X step, left trigger feed.

**Step** and **Target − / +** both move the target by `Tuning step size` (500 RPM). The
gamepad-2 dpad in TeleOp uses its own `Dpad step`. After **Finish** the value boxes stay on the
page, so you can change the target or a gain before you Run the step again.

Values under **Shooter hardware** (reverse motor or encoder, encoder channel, counts per turn) apply
when the shooter starts: after changing one, press **Finish** and **Run** the step again.

## 3. Step by step

### Step 1: directions

Press **Fixed power**. The motor runs at `Tuning fixed power` (0.7) with no speed control.

- The wheel must spin **the shooting way**. If not: set `Reverse motor` to true, Finish, Run again.
- `measured rpm` must be **positive**. If it's negative: set `Reverse encoder` to true, Finish, Run again.
- If `measured rpm` stays at 0: wrong channel, loose cable, or the encoder isn't on the OctoQuad.
  The fault check runs only while **Spin** holds a speed: with more than 0.3 power for a second and
  less than `Encoder fault below` RPM, the page shows **FAULT** and speed control switches off
  (the motor keeps only its feedforward power). Fix the cause, then press Spin again.

Press **Off**.

### Step 2: counts per turn

With the wheel stopped, mark it with tape, then turn it **one full turn by hand** while you watch
`encoder counts`. It should change by `Encoder counts per turn` (8192 for the Through Bore),
give or take a few percent for your hand. If it changes by half or double, the encoder doesn't
turn at the wheel's speed: fix the mount or enter the real count.

This matters more than it looks: a wrong count makes every RPM on the page and in the presets wrong
by the same factor, and the gains end up wrong with it.

### Step 3: measure kS and kV

Press **Measure kS and kV** and step back. The wheel runs at four fixed powers (0.40, 0.55, 0.70
and 0.85) for about 2.6 s each. At each power the page waits 2 s for the speed to settle, then
averages it for 0.6 s. Then it draws a straight line through the four points: where the line
crosses zero RPM is kS, and its slope is kV.

When it's done, the status line shows the new values next to the current ones, and a button
**Save kS …, kV …** appears. Check before saving:

- `1 ÷ kV` should be roughly the wheel's speed at full power: about 6000 for our motor without
  a gearbox. Much lower means friction or a heavy load. Much higher means the counts per turn are wrong.
- kS between 0 and 0.2. Above that, something is rubbing.

The page refuses to give values when:

| Message | Why | What to do |
|---|---|---|
| The wheel hardly turned | Below 20 RPM at power 0.85 | Check the motor, the encoder channel and the counts per turn |
| The points don't lie on a line (r = …) | The speed didn't settle or changed for some other reason | Is the wheel rubbing or hitting something? Run again. A weak battery can do this too |

Press **Save** if the values look right. You can run it again any time, for example after
changing the wheel or its bearings.

**Check by hand (optional).** Press **Fixed power**. The page shows `kV estimate x1000`, which
is kV worked out from this one speed. It should be close to the saved kV × 1000.

### Step 4: kP, the step test

Press **Spin**. The wheel runs to `Tuning target` (4500 RPM). Wait until the measured line sits
on the target line, then press **Step −500** (the size is `Tuning step size`). The target drops by `Tuning step size`, and the
button changes to **Step back up**. Press it to go back up. Do this a few times and watch the
top chart.

| What the measured line does | What to change |
|---|---|
| Takes more than about half a second to reach the new target | Raise `kP` (by half each time) |
| Overshoots and swings around the target | Lower `kP` |
| Looks fine, but the **power** line in the bottom chart is fuzzy and jumps around | Lower `kP`: the noise in the speed reading is being amplified |
| Gets close quickly but stops a bit short | That's normal: kI fixes it in step 5 |

With a good kS and kV, a kP between 0.001 and 0.005 works. Stop at the largest kP that doesn't
make the power line fuzzy. In simulation, more than 0.002 made the power noisier without better
shots, so there is no need to push it.

**Overshoot on the way up.** If the wheel shoots past a higher target and then slowly coasts back
down, it arrived at full power and the speed reading noticed too late: the reading is about half
the `Speed window` plus a loop old. `Target ramp` fixes this: a higher target is raised at this
many RPM per second instead of all at once (the `ramp rpm` line in the top chart). Feedforward
follows the ramp and P only corrects the small difference, so the wheel arrives without
overshoot. Choose about two thirds of how fast the wheel speeds up at full power (read it from the
measured line after a jump with `Target ramp` = 0). Lower targets and the recovery after a shot
are not ramped. 0 turns the ramp off. The integral pauses while the target ramps.

The step test also shows how good the feedforward is. Set `kP` and `kI` to 0 for a moment: the
measured line should still land close to the target. If it's far off, go back to step 3.

### Step 5: kI

Let the wheel run at the target and watch `error rpm` and the I term in the bottom chart.

- The error should shrink to almost zero within a second or two after each step.
- If an error stays: raise `kI`.
- If the speed slowly swings above and below the target (period of a second or more), or
  overshoots after every step: lower `kI`.

The I term only works within `Integral zone` (300 RPM) of the target and adds at most
`Integral limit` (0.15) power. Both are under All values; the defaults are fine.

### Step 6: when is the wheel "ready"?

The wheel counts as ready (the `ready` field, the gamepad rumble, `waitForShooter` in autonomous
and the right trigger in TeleOp) once it has been within `Ready tolerance` (100 RPM) of the target
for `Ready hold time` (60 ms). Keep the defaults unless shots right after "ready" go short: then
make the tolerance smaller.

### Step 7: shoot

Load balls, press **Spin**, wait for ready, then press **Feed 2 s**. The intake runs at
`Tuning feed power` for 2 s.

After each ball the page shows:

- `last dip rpm`: how far the wheel slowed down. The simulation predicts about 300 RPM at 4500 RPM.
- `last recovery ms`: how long it took to get back within the ready tolerance. This decides how
  quickly you can shoot again. The simulation predicts about 170 ms at 4500 RPM and 230 ms at
  5000 RPM ([SHOOTER-PID.md](SHOOTER-PID.md), section 2).
- `shots`: counts each dip deeper than `Shot detection dip` (150 RPM). If it misses balls, lower it.

If recovery is close to those numbers, the motor is already at full power for the whole
recovery and no gain can make it faster: during a dip the power chart sits at 1. Only a lower
speed helps (or a mechanical change). If recovery is much slower and the power is *not* at 1
during the dip, raise kP a little. If the balls come faster than the wheel recovers, set
`Intake waits for speed` to true: TeleOp's intake then pauses until the wheel is ready again.

### Step 8: find the speeds

Shoot from each scoring position and change **Tuning target** (or use Target −/+) until the balls
go in. Write the RPM down. Enter them under **All values**, group **Shooter speeds**:

- `Preset low / mid / high` for gamepad 2 X / Y / A in TeleOp,
- `Autonomous speed` for `shooter(ShooterConfig.autoTargetRpm)` in the routes.

### Step 9: try it in TeleOp

Press **Finish**, stop Calibrate, and run TeleOp. Drive around and shoot. The wheel should act the
same as on the page. TeleOp's loop is slower because it does more, and the tuning step imitates
that (`tuningExtraLoopDelayMs`). If TeleOp is clearly worse, tell the coach.

## 4. Keep the values in git

Everything you saved lives on the Control Hub, in `/sdcard/FIRST/settings/calibration.json`. It
survives restarts and deploys. To put the values in the code as well (so another Control Hub
gets them and they are in git):

1. At the bottom of the page, open **Java for ShooterConfig.java** and click **Copy**.
2. In `configuration/ShooterConfig.java`, select everything from the `BEGIN calibration page values`
   line to the `END calibration page values` line and paste over it.
3. Commit and push.

**Which value wins?** Whichever changed last. A value saved on the page beats `ShooterConfig.java`
until someone changes that line in Java and deploys; then the Java value wins and the page shows a
note about it. **Revert** next to a value on the page throws away the saved value and goes back
to the Java value.

## 5. Testing the software on a small motor

You can try the whole page on the bench with any motor that has an encoder, for example a geared
goBILDA motor. The software works the same way. Only the numbers that assume a fast flywheel
need changing. Without this, Spin reports an encoder fault after a second, because the motor never
reaches 100 RPM.

Example: a goBILDA 117 RPM motor (50.9:1 gearbox).

| Value (All values) | Shooter | 117 RPM test motor | Why |
|---|---|---|---|
| Encoder counts per turn | 8192 | **8192** with a Through Bore on the output shaft; **1425.1** with the motor's own encoder plugged into OctoQuad channel 2 | The RPM shown is the output shaft's |
| Highest believable speed | 7500 | **150** | Just above the free speed |
| Encoder fault below | 100 | **5** | The motor never reaches 100 RPM |
| Speed window | 20 | **50** | With few counts per turn a longer window gives a smoother reading |
| Tuning target | 4500 | **80** | About ⅔ of top speed, as for the shooter |
| Tuning step size | 500 | **10** | About a tenth of the target |
| Ready tolerance | 100 | **3** | |
| Integral zone | 300 | **10** | |
| Shot detection dip | 150 | **5** | |

Change the hardware values first, then press **Finish** and **Run** again. After that, follow the
same steps as above (skip 7 and 8).

What to expect: kV comes out near 1/100 = 0.01 (about 100 RPM at full power, less under load), and
kS is larger than on the flywheel because the gearbox has more friction. The gains scale with kV.
For a first try, use kP ≈ 30 × kV and kI ≈ 30 × kV. For a test motor that's about 0.3, a thousand
times larger than for the shooter. The response looks different from the real shooter's, because
a geared motor with no flywheel speeds up within a fraction of a second. So use the bench to learn
the page and the buttons, not to choose gains for the real shooter.

**Before you put the real shooter back:** the test values are saved on the Control Hub and would
stay there. Click **Revert** next to each value you changed (they show as *measured*), or delete
`/sdcard/FIRST/settings/calibration.json` if nothing else on the robot was calibrated yet.
Don't copy test-motor values into `ShooterConfig.java`.

## 6. Troubleshooting

| Problem | Likely cause |
|---|---|
| Step 6 "Shooter tuning" isn't on the page | The robot runs older code: pull and deploy |
| FAULT: no device called 'octoquad' | The OctoQuad isn't in the robot configuration under that name |
| FAULT: power above 0.3 … but the encoder reads 0 RPM | Wrong channel, cable, reversed encoder, or a test motor (section 5). It appears only during Spin. Fixed power and Measure kS and kV don't check it |
| FAULT reads a few RPM less than `Encoder fault below` | A slow motor or a target that's too low: lower `Encoder fault below` |
| Measured RPM is about twice or half what it should be | Encoder counts per turn |
| Speed reading jumps around by more than 50 RPM at constant speed | Loose encoder mount or a wobbly shaft |
| Wheel never gets to the target | The target is above what the motor can do: 1 ÷ kV is roughly the top speed |
| Spins fine on the page but worse in TeleOp | Slower loop; check `loop ms` in TeleOp telemetry |
| A value goes back to an older number after a deploy | Someone changed that line in `ShooterConfig.java`: the newest change wins |
