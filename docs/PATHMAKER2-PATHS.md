# Writing autonomous paths with PathMaker 2

This guide is for writing and changing autonomous routes. You don't need to know how
PathMaker 2 works inside to use it; that is explained in `pathmaker2/PathMaker2.java` when you
want to dig in.

All routes live in one file, `auto/Routes.java`. That is the only file you need to change for
autonomous.

## 1. The idea

A route is a list of steps, read top to bottom. Each step either **moves the robot** or
**does something** (shooter, intake, servo, wait). PathMaker 2 drives each move as fast as the
robot can while still stopping on the spot, using numbers measured on our robot by the
calibration page. There are no ramps, powers or delays to tune.

```java
public static Route close() {
    FieldPose s = CLOSE_START;
    return Route.start(s)
            .shooter(4500)               // start spinning up; keeps running during the moves
            .to(s.x - 4, s.y - 11, 90)   // drive here and stop
            .waitForShooter(2)           // wait until the wheel is at speed (at most 2 s)
            .feed(5)                     // feed the balls into the shooter for 5 s
            .shooter(0)
            .to(s.x - 44, s.y + 14, 175) // turns to 175° while it drives
            .build();
}
```

A move ends when the robot has stopped within ½ inch and 1° of the target. Each move also has
a timeout (4 s unless you set one), so a robot that gets blocked still finishes the route.

> Before the first autonomous run, the robot must be calibrated: run the **Calibrate** OpMode
> and follow the page at http://192.168.43.1:8090 (see docs/CALIBRATION.md). Until then the
> autonomous shows "NOT CALIBRATED" during INIT and drives with guessed numbers. It may stop a
> few degrees short of a turn and wait for the timeout.

## 2. Coordinates

We use the field coordinates that Pedro Pathing and the Panels field view use:

- The field is 144 × 144 inches. (0, 0) is the bottom-left corner of the field picture in
  Panels; check once which real corner that is on the BIOBUZZ field and write it here.
- **x** goes right and **y** goes up in that picture.
- **Heading** is in degrees, measured from the +x direction, **counter-clockwise is positive**.
  90° faces up the field (+y), 180° faces left (−x), 0° faces right (+x).

The start pose is the one measurement you must make on a real field: put the robot where it
starts, measure the centre of the robot from the left and bottom walls, and note its heading.
Write it once at the top of `Routes.java`:

```java
public static final FieldPose CLOSE_START = new FieldPose(56, 24, 90);   // measured 2026-11-xx
```

Tip: write the other points relative to the start while you are figuring a route out, then
replace them with plain numbers once it works:

```java
.to(s.x - 4, s.y - 11, 90)   // 4 in left, 11 in back
```

## 3. Blue and red: write it once

Write every route **for blue**. The red route is made from it automatically. How depends on
how the BIOBUZZ field is built, which you set with one line at the top of `Routes.java`.
Look at the official field drawing: is the red half the blue half seen in a **mirror**, or the
blue half **turned half way round**?

### Case 1: red is a mirror image of blue

```java
public static final FieldSymmetry SYMMETRY = FieldSymmetry.MIRROR;
```

Every point is flipped across the line down the middle of the field, x = 72:

```
x       → 144 − x
y       → y              (unchanged)
heading → 180° − heading
```

So "left" on blue is "right" on red, and a turn to the left becomes a turn to the right. The
close route from section 1, written for blue, drives this on red:

```java
// blue (what you write)                 // red (made automatically)
Route.start(56, 24, 90)                  // start(88, 24, 90)
        .to(52, 13, 90)                  //  .to(92, 13, 90)    4 in RIGHT, 11 in back
        .to(12, 38, 175)                 //  .to(132, 38, 5)    turns RIGHT to 5°
```

### Case 2: red is blue turned half way round

```java
public static final FieldSymmetry SYMMETRY = FieldSymmetry.ROTATE;
```

Every point is turned 180° around the centre of the field, (72, 72):

```
x       → 144 − x
y       → 144 − y
heading → heading + 180°
```

The red robot starts at the top of the field, facing down, and does exactly what the blue robot
does as seen from its own driver station: "left" is still left and a left turn is still a left
turn. The same blue route drives this on red:

```java
// blue (what you write)                 // red (made automatically)
Route.start(56, 24, 90)                  // start(88, 120, -90)
        .to(52, 13, 90)                  //  .to(92, 131, -90)   4 in left, 11 in back
        .to(12, 38, 175)                 //  .to(132, 106, -5)   turns left to -5°
```

### What does not change

Shooter, intake, servo, speed, timeout and wait steps are the same for both colours. The
start pose is transformed like any other point, so you only measure the blue one.

This is all the code there is for it (`auto/FieldSymmetry.java`):

```java
public FieldPose apply(FieldPose p) {
    switch (this) {
        case MIRROR: return new FieldPose(144 - p.x, p.y, wrap(180 - p.heading));
        default:     return new FieldPose(144 - p.x, 144 - p.y, wrap(p.heading + 180));
    }
}
```

Check it once on the field: run the red OpMode on the red side, at low speed.

### One OpMode per start and colour

The drive team still just picks "Close Blue" from the Driver Station list. Each OpMode is a
three-line file that names the colour and the route; you never copy a route:

```java
@Autonomous(name = "Close Blue", group = "Auto")
public class AutoCloseBlue extends AutoBase {
    public AutoCloseBlue() { super(Alliance.BLUE, Routes.close()); }
}
```

`AutoCloseRed` is the same with `Alliance.RED`. For a new start position, add a route to
`Routes.java` and two of these files.

TeleOp uses the same symmetry: after autonomous, "forward" on the left stick points away from
that alliance's drivers (`BLUE_DRIVER_FORWARD` in `Routes.java`).

## 4. The steps

### Moving

| Step                     | What it does                                                                                                                         |
| ------------------------ | ------------------------------------------------------------------------------------------------------------------------------------ |
| `to(x, y, heading)`      | Drive straight to the point and stop. The heading changes smoothly during the move.                                                  |
| `through(x, y, heading)` | Drive towards the point but don't stop: the next move starts about 3 in before it. Use this for corners you just need to get around. |
| `turnTo(heading)`        | Turn in place.                                                                                                                       |
| `speed(0.5)`             | Use this fraction of top speed for the moves after it, e.g. near a wall or while intaking. `speed(1)` goes back to full speed.       |
| `timeout(3)`             | The timeout in seconds for the next move only.                                                                                       |

A row of `through` points followed by a `to` drives a smooth chain, for example around an
obstacle:

```java
.through(40, 40, 90)
.through(40, 80, 90)
.to(60, 100, 45)
```

### Doing things

| Step | What it does |
|---|---|
| `shooter(rpm)` | Set the shooter speed in real RPM (0 = off). It keeps the speed with the PID during the steps that follow. `ShooterConfig.autoTargetRpm` is the usual value. |
| `waitForShooter(maxSeconds)` | Wait until the shooter is at speed. |
| `intake(power)` | Set the intake power, −1 to 1. |
| `servo(position)` | Move the intake servo, 0 to 1. |
| `feed(seconds)` | Shoot: servo to its feed position and the intake at `feedIntakePower`, wait, then servo back and the intake as it was. The values are in `RobotConfig.Intake`. |
| `pause(seconds)` | Wait; the robot holds its position. (Not called `wait`: Java already has a `wait()` that would be used instead and crash.) |

Shooter, intake and servo steps happen at the moment the step is reached and stay set until
you change them: `intake(0.8)` before a `to(...)` runs the intake during that drive, and
between two `through` points it starts when the robot heads for the second one.
`waitForShooter`, `feed` and `pause` stop the robot; it holds its position while they run.

To add a step for a new mechanism, see section 7.

## 5. Making a route: step by step

1. **Sketch it** on the field drawing with the start pose and the points where the robot must
   stop. Fewer points is better: PathMaker 2 drives straight between them.
2. **Write it** in `Routes.java` with `to(...)` for each stop.
3. **First run at low speed:** keep `speed(0.5)` at the top. Watch the robot and the
   telemetry, which shows the step number, the target and how far off the robot is.
4. **Fix the points**, not the controller: if the robot stops 2 in short of where you want it,
   the point is wrong (or the start pose is). Move the point.
5. **Speed up:** remove `speed(0.5)`. Keep a lower speed only where it matters, such as close
   to a wall or while collecting.
6. **Shorten the waits:** shorten `feed` to just long enough for all the balls.
7. **Check red:** run the red OpMode once on the red side.

If something looks wrong with the *driving itself* (it overshoots, wobbles or crawls at the
end), that's not the route: tell the coach, it's a calibration or PathMaker issue.

## 6. Example: Autonomous, close route, blue alliance

Spin up shooter, back up 11 inches, shoot, park while avoiding collision with hive support legs.

```java
public static Route close() {
    FieldPose s = CLOSE_START;                  // heading 270°: the shooter is oriented towards the hive
    return Route.start(s)
            .speed(0.5)                         // first tests: raise to 1 once it drives well
            .shooter(ShooterConfig.autoTargetRpm)
            .to(s.x, s.y + 11, 270)             // back up 11 in towards hive
            .waitForShooter(4)
            .feed(4)                            // shoot
            .shooter(0)
            .through(25, 25, 270)               // around hive
            .to(10, 70, 270)                    // to parking
            .build();
}
```

The far route is in `Routes.far()`.

## 7. Adding a mechanism

Example: a new servo, `arm_servo`, that the route should move during autonomous with a new
step `arm(position)`. Four files change; `Routes.java` then uses the step like any other.

### Step 1: robot configuration on the Driver Station

Add the servo to the active configuration (Configure Robot → Control Hub → Servos), on the
port it is plugged into, with the name `arm_servo`. Save and activate the configuration.

### Step 2: `configuration/RobotConfig.java`, its name and settings

Add the name to the `Hardware` group:

```java
public static String armServoName = "arm_servo";
```

and, below the `Intake` group, a group for its settings:

```java
/** Arm servo. */
@Configurable
public static class Arm {
    public static double startPosition = 0;   // where autonomous puts it at the start
}
```

### Step 3: `hw/Robot.java`, fetch the hardware

Next to `intakeServo`, add the field:

```java
public final Servo armServo;
```

In the first constructor, `Robot(HardwareMap hardwareMap)`, next to the line that gets
`intakeServo`:

```java
armServo = hardwareMap.get(Servo.class, RobotConfig.Hardware.armServoName);
```

In the second constructor (for the laptop simulation, which has no arm):

```java
this.armServo = null;
```

Java insists that every constructor sets a `final` field, so the build fails without this line.

### Step 4: `auto/Route.java`, the new step

Add `ARM` to the `Kind` list, under "things the robot does":

```java
SHOOTER, WAIT_FOR_SHOOTER, INTAKE, SERVO, FEED, WAIT, ARM
```

and a method in the `Builder`, next to `servo(...)`:

```java
/** Arm servo position, 0 to 1. */
public Builder arm(double position) { return add(Kind.ARM, position); }
```

### Step 5: `auto/RouteRunner.java`, what the step does

In `doNow(...)`, add a case to the `switch`:

```java
case ARM: if (robot.armServo != null) robot.armServo.setPosition(s.value); break;
```

If the arm must be in a known place when autonomous starts, add this line to `start()`,
next to the `intakeServo` line:

```java
if (robot.armServo != null) robot.armServo.setPosition(RobotConfig.Arm.startPosition);
```

### Step 6: use it in `Routes.java`

```java
.arm(0.8)                // happens when the step is reached, the robot keeps going
.to(30, 40, 90)          // the arm moves while the robot drives
.arm(0.2).pause(0.5)     // move it and give the servo half a second before the next step
```

That's all. Nothing else is needed for red: only moves are mirrored, so `arm(0.8)` is the same
for both colours. The telemetry shows the step as `arm(0.8)`.

### A step that takes time

`arm(...)` is instant: the route goes straight on. For a mechanism that must finish before the
robot moves on, make the step a **wait**. The robot then holds its position while it runs, like
`feed` does. Example: `lift(seconds)` runs a lift motor up for a time, then stops it.
(This assumes `liftMotor` and `RobotConfig.Lift.power` were added as in steps 1 to 3, using
`DcMotorEx` instead of `Servo`.)

1. `Route.java`: add `LIFT` to `Kind` and the builder method:

   ```java
   public Builder lift(double seconds) { return add(Kind.LIFT, seconds); }
   ```

   and add it to `isWait()`:

   ```java
   public boolean isWait() { return kind == Kind.WAIT_FOR_SHOOTER || kind == Kind.FEED || kind == Kind.WAIT || kind == Kind.LIFT; }
   ```

2. `RouteRunner.java`: start it at the end of `startWait(...)`:

   ```java
   if (s.kind == Route.Kind.LIFT) robot.liftMotor.setPower(RobotConfig.Lift.power);
   ```

   and stop it in `endWait()`, before `waitStep = null;`:

   ```java
   if (waitStep != null && waitStep.kind == Route.Kind.LIFT) robot.liftMotor.setPower(0);
   ```

   `waitFinished()` needs no change: a wait ends when its seconds are up. To end it early on
   a condition instead (a touch sensor, an encoder position), add a line there like the one for
   `WAIT_FOR_SHOOTER`:

   ```java
   if (waitStep.kind == Route.Kind.LIFT) return t > waitStep.value || robot.liftAtTop();
   ```

   Keep the time limit in the condition, so a stuck mechanism can't stop the route.

### Rules of thumb

- **Instant or wait?** If the robot may keep driving while the mechanism works, use an
  instant step (`doNow`). If the next step needs it finished, use a wait.
- **Never use `sleep()` or a `while` loop** in a step. The route, the shooter PID and the
  driving all share the same loop, and a sleep stops all of them.
- **Give each mechanism a safe start state** in `start()`, and in TeleOp set it when TeleOp
  starts, so it doesn't jump when the driver touches a button.
