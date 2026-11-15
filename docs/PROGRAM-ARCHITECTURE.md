# PathMaker and Pedro Pathing: program architecture

As of 2026-11-15. Covers PathMaker 1 (`pathmaker/`, the student's `main`), PathMaker 2
(`pathmaker2/` plus `auto/Route` and `auto/RouteRunner` on the student's `pm_upgrade`) and
Pedro Pathing 3 (core 3.0.2, revhub 3.0.2, Ivy 1.1.1).

## Summary

All three systems are controllers that run inside the OpMode loop, and each is sequenced by a
**finite state machine**. They differ in where that machine lives and how explicit it is:

- **PathMaker 1** is one hand-written, global FSM (`PathMakerStateMachine`) with an explicit
  state enum. Paths are a `switch` over named path IDs that set static goal variables. Each
  axis (x, y, turn) has its own ramp controller, and the code sleeps to hold a 40 ms step.
- **PathMaker 2** is a pure, stateless control law plus a sequencer that reads data. A route is
  a list of step objects made with a builder. The runner is a small FSM whose state is a step
  index plus a phase. The control law drives one 2D vector straight at the target, limited by
  the measured top speed and braking distance.
- **Pedro Pathing** is a path-following library. Paths are Bézier curves chained together.
  `Follower.update()` projects the robot onto the curve and adds up drive, translational,
  heading and centripetal correction vectors. Pedro itself has only a small mode machine.
  Sequencing is written by the user in the OpMode, usually as `switch (pathState)`.

## Shared building blocks

Every system has the same four layers. They differ in how cleanly the layers are separated.

| Layer | PathMaker 1 | PathMaker 2 (pm_upgrade) | Pedro Pathing 3.0.2 |
| --- | --- | --- | --- |
| Loop | `PathMakerStateMachine.updateAuto()` from the OpMode; `moveRobot()` sleeps to fill a 40 ms step | `RouteRunner.update()` from the OpMode; never blocks | `Follower.update()` from the OpMode; never blocks; dt from `System.nanoTime()` |
| Pose source | `op/RobotPose` (static): 3 dead wheels, `readPose()` once per loop | Pedro `Localizer` (OctoQuad), read through `MotionState` | `Localizer` interface; `revhub` has OctoQuad, Pinpoint, OTOS, two- and three-wheel |
| Controller | `PathManager.calculateCorrectionPower()` per axis | `PathMaker2.update()`, a pure function of pose, velocity and target | `Algorithm` interface; default `Foresight` |
| Output | `RobotPose.updatePose(y, x, turn)` writes the motors | Pedro `Drivetrain` (`Mecanum`) via `DrivePowers` | `Drivetrain` interface: `Mecanum`, `Swerve` |
| Coordinates | Starts at (0, 0, 0) wherever the robot is; y forward, x right, clockwise turns positive | Pedro field: 144 × 144 in, counter-clockwise turns positive | Same as PathMaker 2 |

All of them are **cooperative**: nothing runs on its own thread, so the OpMode loop must call
`update()` every cycle. The one exception is PathMaker 1's `Thread.sleep()` inside
`moveRobot()`. It blocks everything else in the loop, including the shooter PID.

## PathMaker 1

PathMaker 1 is three static classes that share global state through `public static` fields.
There are no objects to create and no interfaces.

- **`PathMakerStateMachine`** decides what happens next and runs the main loop body.
  - It holds `pm_state` (the FSM state), `control_mode` (TELEOP or AUTONOMOUS) and `nextPath`,
    an index into `PathDetails.autoPathList`.
  - `updateAuto()` reads the pose, runs the `switch` on `pm_state`, then updates the shooter.
- **`PathDetails`** holds the paths, written as code.
  - `initAutoPathList()` builds the list of path IDs (B21, B22, …) for the chosen strategy.
  - `setPath(path)` first calls `initializePath()`, which resets about 30 static settings to
    their defaults. Then a `switch` over the `Path` enum sets the path's values:
    - the goals (`xFieldGoal_in`, `yFieldGoal_in`, `aFieldGoal_deg`);
    - a start delay for each axis;
    - `powerScaling` and `pathTime_ms`;
    - the mechanism values (`targetRpm`, `intake_power`, `intake_servo_position`).
  - Each case also sets `pm_state = AUTO_ExecutePath`. So the path data, not the state
    machine class, makes that state change.
- **`PathManager`** is the controller. `moveRobot()` does this each loop:
  1. `calculateCorrectionPower()` computes one power per axis. It is full power outside the
     ramp reach and ramps linearly to zero inside it. It also has an "energy" brake and limits
     how fast the power may rise.
  2. `balancePower()` splits the power budget across the three axes.
  3. It writes the motors and sleeps until `timeStep_ms` has passed.
  4. When all three errors are inside the target zone, it latches `inTargetZone`.

What follows from this design:

- **Dog-leg motion.** x, y and heading are controlled separately. When the axes finish at
  different times, the robot drives a dog-leg instead of a straight line.
- **Two ways a path ends:** `inTargetZone`, or `pathTime_ms` running out. Paths also run out
  the timer on purpose, for rolling stops and for timed waits with `powerScaling = 0`.
- **One path at a time.** Everything is static, so only one path can run at a time.
- **Settings carry over.** A setting changed in one path case stays changed until
  `initializePath()` resets it.
- **Hard to test.** Off the robot, the code can only be tried through `RobotPoseSimulation`.

## PathMaker 2

PathMaker 2 separates **what** to do (route data), **when** to do it (a sequencer) and **how**
to drive (a control law). It also plugs into Pedro's `Follower` as an `Algorithm`, so it uses
Pedro's localizer and drivetrain.

- **`auto/Route` + `Route.Builder`**: the route as data.
  - A route is a list of `Step` objects made with a builder that chains calls:
    `Route.start(s).shooter(4500).to(…).waitForShooter(2).feed(5).build()`.
  - There are three kinds of step:
    - moves: `TO`, `THROUGH`, `TURN`;
    - instants: `SHOOTER`, `INTAKE`, `SERVO`, `SPEED`, `TIMEOUT`;
    - waits: `WAIT_FOR_SHOOTER`, `FEED`, `WAIT`.
  - `forAlliance()` returns a mirrored or rotated copy, so red routes are made from blue ones.
  - `auto/Routes` holds the actual routes as plain data.
- **`auto/RouteRunner`**: the sequencer. It is an object with a three-state enum (MOVING,
  WAITING, DONE) plus a step index. `advance()`:
  1. runs every instant step at once;
  2. groups consecutive `through` moves that end in a `to` into one chain;
  3. turns that chain into Pedro `Path` segments and calls `follower.follow()`.

  Actions placed between moves are attached to the segment where they belong. They run when
  the robot starts that segment.
- **`pathmaker2/PathMaker2Algorithm`**: the adapter between Pedro and the control law.
  - It implements Pedro's `Algorithm` interface, and Pedro hands it the `PathTracker`.
  - It uses only each segment's end point and calls the control law.
  - It calls `tracker.advance()` when the segment is done or its timeout has passed.
  - `calculateHold()` uses the same law with `hold = true`.
- **`pathmaker2/PathMaker2`**: the control law. It is plain Java with no hardware or Pedro
  imports, and it drives one 2D vector straight at the target.
  - The speed is the lowest of three limits: top speed, braking speed √(2·a·d), and approach
    speed `approachGain · d`.
  - Power is kS + kV·v plus feedback on the measured speed. When the robot is too fast, the
    power is cut so the motors brake.
  - All robot constants come from the calibration page (`params()` reads `Calibration`).

Between calls, the control law only keeps its ramped speed commands and a `braking` flag that
switches with a dead band. That makes it easy to test. The same code runs on the bench adapter
and in the laptop simulator.

## Pedro Pathing

Pedro 3 is built around interfaces. The `Follower` owns three parts that can each be swapped
for another implementation (the "strategy" design pattern):

- **`Localizer`** gives the pose, velocity and twist as one `MotionState`. The `revhub` package
  has OctoQuad, Pinpoint, OTOS and two- or three-wheel localizers. There is also a
  `FusionLocalizer` that uses a Kalman filter.
- **`Drivetrain`** turns `DrivePowers` (forward, lateral, turn) into wheel powers. The
  implementations are `Mecanum` and `Swerve`.
- **`Algorithm`** turns (path, state, dt) into `DrivePowers`. The default is **`Foresight`**;
  PathMaker 2 is another implementation.

**Paths are geometry, not steps:**

- A `Curve` (`Line`, `BezierCurve`, `CompoundCurve`) gives the position, tangent, normal and
  curvature at a parameter t from 0 to 1. It also finds the t closest to a given point.
- A `Path` adds a heading `Interpolator`: constant, linear, facing a point, piecewise, or a
  custom function of the curve. It can also carry `Modifier`s, settings that apply while that
  segment runs and are undone afterwards.
- `CompoundPath`, made with `Paths.path(a, b, …)`, chains several paths. A `PathTracker` is a
  queue of `PathSegment`s with `current()`, `advance()` and `done()`.

**What `Foresight.calculatePath()` does each loop:**

1. Find the closest t on the current segment. If t is near 1, call `advance()` and start again
   on the next segment.
2. Predict where the robot would stop if it braked now (`getBrakeDisplacement`). Then find the
   closest point again, from that predicted pose (hence the name "Foresight").
3. Compute the speed from which the robot can still brake in time. If that speed is zero or
   less, brake, or skip ahead to the next segment when `pathSkip` is on.
4. Build four parts:
   - a drive vector along the tangent;
   - a translational correction along the normal;
   - heading feedforward;
   - heading feedback.

   The drive vector is scaled down when the robot is far off the path or its heading.
5. `ForesightPowerAllocator` splits the power budget among these parts. The result goes to the
   `Drivetrain`.

**Sequencing is not part of Pedro.** The library offers `follow()`, `hold()`, `isBusy()` and
`atParametricEnd()`; the OpMode decides what happens next. Usually that is a
`switch (pathState)` in the loop. Pedro's command library, Ivy
(`com.pedropathing.ivy:pedro:1.1.1`), offers commands instead.
`PedroCommands.follow(follower, path)` makes a command that calls `follow` when it starts and
finishes on `atParametricEnd()`.

## State machines

All three are finite state machines. In each one, the loop checks the current state's exit
conditions once per cycle; nothing sends them events.

Strictly speaking, each is an *extended* FSM. A small set of named states is combined with
variables that are also part of the real state: a path or step index, timers and the target.
None of them needs a stack or unbounded memory, so none can do more than a finite state
machine can.

### PathMaker 1: one flat machine (`PathMakerStateMachine.pm_state`)

```mermaid
stateDiagram-v2
    direction LR
    AUTO_SET_PATH --> AUTO_ExecutePath : setPath()
    AUTO_ExecutePath --> AUTO_NEXT_PATH : goal or timeout
    AUTO_NEXT_PATH --> AUTO_SET_PATH : more paths left
    AUTO_NEXT_PATH --> DONE : list ended
    note right of AUTO_ExecutePath : moveRobot() + sleep every loop
```

### PathMaker 2 on Pedro: RouteRunner drives the Follower

```mermaid
stateDiagram-v2
    state "RouteRunner.state + step index" as RR {
        WAITING --> MOVING : move step
        MOVING --> WAITING : wait step
        MOVING --> DONE : route ended
        WAITING --> DONE : route ended
    }
    state "Follower.mode (Pedro)" as F {
        FOLLOW --> HOLD : path done (holdEnd)
        FOLLOW --> IDLE : path done (no holdEnd)
        MANUAL
        note right of FOLLOW : segment i of n, Algorithm calls advance()
    }
    RR --> F : MOVING calls follow(chain)
    F --> RR : following() false ends MOVING
```

`follow()`, `hold()`, `manual()` and `stop()` switch the Follower from any mode to another.
The only change it makes by itself is from FOLLOW to HOLD or IDLE, when the path is done.

### Comparison

| | PathMaker 1 | PathMaker 2 `RouteRunner` | Pedro `Follower` | Pedro user code |
| --- | --- | --- | --- | --- |
| Named states | 10 in the enum; autonomous uses 5 (SET_PATH, ExecutePath, NEXT_PATH, DONE, IDLE) | 3 (MOVING, WAITING, DONE) | 4 (FOLLOW, HOLD, MANUAL, IDLE) | Whatever the OpMode defines, usually `int pathState` |
| Extra state variables | `nextPath`, path timer, ~30 static settings | step index, chain segments, wait timer | `PathTracker` segment index, hold pose | path timer, flags |
| What changes state | Conditions in `updateAuto()`; `setPath()` in another class also sets `pm_state` | Conditions `!follower.following()` and `waitFinished()` | Calls from outside (`follow`, `hold`, `manual`, `stop`); one change by itself, from FOLLOW to HOLD or IDLE | Conditions such as `!follower.isBusy()` or a timer |
| When the actions run | In each state, every loop (a "Moore" machine) | When the state changes: `advance()` runs instant steps and starts the next move or wait (a "Mealy" machine) | In each mode, every loop | Usually once, on entering a state: `follow(path)`, then wait |
| Steps that take no time | Each bookkeeping state costs one full loop (40 ms or more) | All run within one loop | n/a | Depends on the code |
| Structure | Flat, global, static | One object per route; drives the Follower | Nested: FOLLOW contains the segment counter | Flat, on top of the Follower |

**PathMaker 2 on Pedro is a nested state machine** (a "statechart"). RouteRunner's MOVING
state runs the Follower's FOLLOW mode, which in turn contains the segment counter that the
`Algorithm` advances. Each layer is a separate object. It asks the layer below for its state
every loop rather than being notified.

**The shooter runs alongside the route, as a parallel region.** It runs every loop whatever
the route is doing. On pm_upgrade, `Robot.update()` calls `shooter.update()`; in PathMaker 1 it
is called at the end of `updateAuto()`.

**Weak spots in PathMaker 1's state machine:**

- Three states are never used in autonomous: AUTO_BACKBOARD, AUTO_APRILTAG and
  AUTO_APRILTAG_ExecutePath.
- The "robot at rest" transition is commented out.
- `pm_state` is `public static`, so the path data in `PathDetails` sets the state directly. To
  follow the transitions you have to read both classes.

## Comparison and recommendations

| | PathMaker 1 | PathMaker 2 | Pedro (Foresight) |
| --- | --- | --- | --- |
| Route written as | `switch` cases that set static fields | Builder calls: `to`, `through`, `shooter`, `feed` | `Path` objects (lines, Bézier curves) plus OpMode code |
| Path shape | None: a goal per axis, so dog-leg motion | Straight lines between points; `through` makes corners | Any curve; the robot follows the whole curve, not just its end |
| Speed profile | Full power, then a linear ramp inside a reach set by hand | Limited by braking, √(2·a·d), with the measured braking | Predicts the braking distance ("foresight") along the curve |
| Tuning | Reach, zone, minimum power and scaling for each path | Measured by the calibration page; a few settings | Config values plus Pedro's tuning procedures |
| Mechanism actions | Fields in each path case | Steps in the same route list | Callbacks or commands, written by the user |
| Testable off the robot | Hardly (global static state) | Yes: the control law is plain Java | Yes: the interfaces can be replaced by fakes |
| Blocks the loop | Yes: `Thread.sleep` in `moveRobot()` | No | No |

Recommendations:

1. **Keep pm_upgrade's layers.** They are: route data → RouteRunner (FSM) → Follower (FSM) →
   Algorithm (control law). To add a feature, add a step `Kind` and handle it in `doNow()` or
   `startWait()`; don't add states.
2. **React during a move from the runner.** If the robot must react during a move (stop at a
   sensor, give up after a time), check for it in `RouteRunner.update()` while MOVING. Don't
   add a flag to the control law.
3. **Switching the drive law is one line:** `follower.setAlgorithm(...)` with `Foresight` or
   PathMaker 2. That keeps a comparison on the same route cheap.
4. **Use Pedro for curved paths:** `Paths.curve(...)` with Foresight. PathMaker 2 only uses each
   segment's end point.
