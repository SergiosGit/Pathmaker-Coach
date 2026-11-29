# Robotics Path-Following Algorithms & FTC Library Comparison

## Part 1: Path-Following Algorithms & Tradeoffs

In a robotics pathing library, path-following algorithms (often called local planners or trajectory trackers) are responsible for generating motor velocities or steering angles to keep a robot on a pre-computed path.

For most mobile robotics projects, **Pure Pursuit** is a strong starting point because it is easy to implement, computationally cheap, and naturally smooths out sharp corners in a path.

### Common Path-Following Algorithms

* **Pure Pursuit.** A geometric controller that calculates the curvature needed to drive the robot from its current position to a moving "lookahead point" a fixed distance ahead on the path.
* **Stanley Controller.** A geometric controller (famous from the DARPA Grand Challenge) that steers based on both the robot's heading error and its cross-track error (perpendicular distance) measured from the front axle.
* **PID / Ramsete Controllers.** Feedback controllers that adjust linear and angular velocities based on real-time position and heading errors. Ramsete is a non-linear variant heavily used in differential-drive libraries (like WPILib).
* **Dynamic Window Approach (DWA).** A velocity-sampling local planner that simulates multiple short trajectories within the robot's acceleration limits and picks the one that best follows the path while avoiding nearby obstacles.
* **Model Predictive Control (MPC) / MPPI.** Optimization-based controllers that use a physics model of the robot to predict future states over a time horizon and compute the optimal control inputs.

### Tradeoffs Comparison

| Algorithm | Best For | Pros | Cons |
| :--- | :--- | :--- | :--- |
| **Pure Pursuit** | Differential drive, general mobile robots | Very simple math, low CPU usage, smooth tracking | Cuts corners at high speeds; sensitive to lookahead distance tuning |
| **Stanley** | Ackermann (car-like) steering | No lookahead distance to tune; converges smoothly to the path | Can oscillate at low speeds or on sharp path discontinuities |
| **Ramsete / PID** | Differential drive, precise pose tracking | Handles time-parameterized trajectories well; predictable | Struggles if knocked far off-path; no built-in obstacle avoidance |
| **DWA** | Indoor robots with dynamic obstacles | Respects acceleration limits; avoids unexpected obstacles | Can get stuck in local minima; doesn't track exact timing well |
| **MPC / MPPI** | High-speed vehicles, complex kinematics | Highest accuracy; handles dynamics, constraints, and obstacles | High CPU load; requires an accurate physics model of the robot |

### How to Choose

* **Choose Pure Pursuit** if you want to get running quickly on a differential-drive robot and don't need strict velocity timing.
* **Choose Stanley** if you are building a car-like (Ackermann) robot that needs to stay tightly locked onto a lane or line.
* **Choose DWA or MPC** if your robot operates around moving obstacles or drives fast enough that wheel slip and momentum significantly affect its path.

---

## Part 2: FTC Pathing Libraries — Road Runner vs. Pedro Pathing

In the FTC ecosystem, **Road Runner** and **Pedro Pathing** represent two fundamentally different control philosophies mapped directly onto the algorithms above: **time-parameterized trajectory tracking** versus **time-independent geometric vector following**.

For competitive FTC autonomous routines, **Pedro Pathing** is often preferred because its reactive vector control handles mid-path bumps and sharp turns much faster, whereas **Road Runner** is better when you need strict velocity timing and pre-planned motion profiles.

### Where Each Library Falls

* **Road Runner (Feedforward + Pose PID Trajectory Tracker).** Road Runner generates a **time-parameterized motion profile** before the robot moves, mapping out exact target positions, velocities, and accelerations for every millisecond of a spline. During execution, it uses an open-loop feedforward model (`kV`, `kA`, `kStatic`) to drive those target velocities and relies on translational (X/Y) and heading PID controllers to fix pose errors. This places it directly in the **PID / Trajectory Tracking** family.
* **Pedro Pathing (Reactive Vector / Guiding Vector Field Controller).** Pedro Pathing uses a **time-independent Guiding Vector Field (GVF)** approach combined with feedforward and feedback control. Instead of chasing a virtual clock along a spline, it continuously calculates directional vectors based on the robot's current position relative to a Bézier curve—combining a **centripetal vector** (to counter outward drift in turns), a **translational vector** (to pull the robot back onto the curve), and a **path-tangent vector** (to drive forward). This makes it a close cousin to **Pure Pursuit** and **Stanley**, adapted specifically for holonomic (mecanum/swerve) drivetrains.

### Direct Comparison

| Feature | Road Runner | Pedro Pathing |
| :--- | :--- | :--- |
| **Control Paradigm** | Time-parameterized motion profiling + Feedforward & Pose PID | Time-independent Guiding Vector Field (GVF) + Reactive Vectors |
| **Path Geometry** | Quintic/cubic splines and lines | Quadratic/cubic Bézier curves and lines |
| **Reaction to Bumps** | **Rigid.** The trajectory clock keeps ticking; the robot fights to catch up to where it *should* be in time, often causing violent jerks or overshoot. | **Fluid.** Because there is no strict time clock, it smoothly recalculates a new vector from its displaced position back onto the curve. |
| **Tuning & Setup** | **Heavy.** Requires multi-step system identification (`kV`, `kA`, `kStatic`, track width, dead wheel weights, and follower PIDs). | **Lighter.** Focuses on localizer setup, zero-power acceleration/deceleration constants, and vector PID gains. |
| **Speed & Cycle Time** | Slower around tight corners due to conservative velocity/acceleration constraints. | Faster cycle times; uses braking profiles and centripetal correction to carry speed through curves. |

### Key Tradeoffs in FTC

* **Time Synchronization vs. Spatial Accuracy.** Road Runner excels when you need to trigger a mechanism at an exact second or synchronize motion with a timer (using temporal markers). However, if a wheel slips or another robot bumps yours, the time-based profile works against you.
* **Pre-Computed Optimization vs. On-the-Fly Adaptation.** Because Road Runner pre-computes entire trajectories, changing paths dynamically mid-match is slow and clunky. Pedro Pathing’s vector math is lightweight enough to generate and chain paths dynamically on the fly.
* **Drivetrain Constraints.** Road Runner supports differential (tank) and mecanum drivetrains, while Pedro Pathing is specifically built around holonomic drivetrains (mecanum or swerve) that can translate and rotate independently.

---

## Part 3: PathMaker 1 and PathMaker 2

PathMaker is this team's own pathing code. It is not a path *tracker* like the algorithms in Part 1: it is a **go-to-point controller**. A route is a list of target poses (x, y, heading). The robot drives to each one, and the shape of the path between two targets is not part of the plan. In the terms of Part 2, both PathMaker versions are **time-independent**, like Pedro Pathing: there is no trajectory clock, and every loop starts again from where the robot actually is.

More detail: [PROGRAM-ARCHITECTURE.md](https://github.com/SergiosGit/Pathmaker-Coach/blob/master/docs/PROGRAM-ARCHITECTURE.md) (code structure and state machines), [PATHMAKER2-WHITEPAPER.md](https://github.com/SergiosGit/Pathmaker-Coach/blob/master/docs/PATHMAKER2-WHITEPAPER.md) (the control law) and [PATHMAKER2-PATHS.md](PATHMAKER2-PATHS.md) (writing routes). The first two, and the benchmark plan below, are in the Pathmaker-Coach repo.

### PathMaker 1: three independent axes

PathMaker 1 controls x, y and heading **separately**. Each axis has its own power limit, its own ramp distance (the power falls off linearly as the robot gets near the target) and its own start delay. The three powers are then added into mecanum wheel powers.

* **Algorithm family:** per-axis proportional control with saturation. Each axis is a P-controller with a power limit, plus a minimum power. There is no feedforward model and no speed feedback.
* **Consequences:**
  * Each axis finishes at its own time, so a diagonal move turns into an **L-shape** or a curve rather than a straight line.
  * The ramp distances are tuned by hand. If a ramp is shorter than the robot's real stopping distance, the robot **overshoots**.
  * Every step needs powers, ramps and delays chosen for it, so the tuning is per route, not per robot.
  * There is no hold mode: when a step ends, the robot stops pushing.
  * It is a flat state machine with a blocking sleep between loops, so every bookkeeping state costs a loop.

### PathMaker 2: one vector, as fast as the robot can still stop

PathMaker 2 keeps the go-to-point idea but replaces the three axis controllers with one control law built from measured robot constants. It runs as an `Algorithm` inside Pedro's `Follower`, so it uses Pedro's localizer, motor output and loop.

Each loop it does the following:

1. **Direction:** one 2D vector **straight at the target** from the current position, so the robot drives a straight line.
2. **Speed:** the lowest of three limits:
   * the measured top speed in that direction (forward and sideways top speeds blended for a diagonal);
   * the speed from which the robot can still brake to a stop at the target, v = √(2·a·d), using the *measured* braking deceleration times a safety margin;
   * a gentle final approach, v = k·d.

   Speed-ups are rate-limited so the wheels don't slip. Slow-downs are applied at once.
3. **Power:**

   > `power = kS + kV · speed + speedGain · (speed − measured speed)`

   This is feedforward from the calibration plus a little feedback on the measured speed.
4. **Braking:** if the robot is faster than the planned speed while slowing down for the target, the power along the path is **cut to zero** so the motors brake. At cruise speed a small overshoot is left to the speed feedback. On this robot, braking is about five times faster than coasting with positive power. A dead band (`brakeSlack`) stops the power switching on and off.
5. **Heading:** the same three-limit scheme. The heading can be constant, change linearly along the move, or face along the direction of travel.
6. **Output:** wheel powers are scaled by the largest wheel, and battery voltage is compensated.

A step ends when the robot has **stopped** within ½ inch and 1°. A pass-through point counts as reached within 3 inches, or once the robot is past it.

* **Algorithm family:** a **minimum-time (bang-bang-like) velocity profile computed online** from the remaining distance, plus feedforward and a small amount of speed feedback.
  * It is close to Road Runner's feedforward model (`kS`, `kV`) without the pre-computed, time-indexed trajectory.
  * It is close to Pedro's reactive style without the path-shape (translational and centripetal) vectors.
  * Within Part 1 it sits nearest to **PID / point stabilization**, with a physics-based speed limit instead of hand-tuned gains.
* **Tuning:** the robot constants (`kS`, top speeds, braking rates, still-noise) all come from the calibration page. Nothing has to be tuned by hand for a first run. The remaining settings, such as margin, dead band and approach gain, are choices made once per robot, not per route.

### Comparison with Road Runner and Pedro Pathing

| Feature | Road Runner | Pedro Pathing | PathMaker 1 | PathMaker 2 |
| :--- | :--- | :--- | :--- | :--- |
| **Control paradigm** | Time-parameterized profile + feedforward + pose PID | Time-independent guiding vectors along a curve | Independent P-ramps on x, y, heading | Time-independent go-to-point with online stopping-distance profile + feedforward |
| **Path geometry** | Splines | Bézier curves and lines | Points only (path shape emerges from the axes) | Straight lines between points; pass-through points for corners and curves |
| **Diagonal moves** | On the spline | On the curve | L-shaped / curved | Straight line |
| **Reaction to bumps** | Rigid (chases the clock) | Returns to the curve | Continues per axis toward the target | Drives straight to the target from wherever it is; it does not return to the original line |
| **Stopping** | Profile decelerates on schedule | Zero-power-deceleration model + PID | Hand-tuned ramp; overshoots if too short | Measured braking rate with margin; designed for no overshoot |
| **Tuning** | Heavy system identification | Localizer, deceleration constants, PIDs | Per-step powers, ramps, delays | Calibration page measures everything; a few one-time settings |
| **Hold at end** | Yes | Yes | No | Yes |
| **Mechanism timing** | Temporal / displacement markers | Callbacks and commands | Separate state machine per mechanism | Route steps (shooter, feed, servo, wait) in the same list as the moves |

### Tradeoffs of the PathMaker 2 approach

* **Simplicity versus path shape.** Because PathMaker 2 only knows the next target point, it cannot follow a smooth curve exactly. Curves are approximated by pass-through points. Pedro is the better choice when a curved path must be followed closely, for example around a field element with little clearance.
* **Measured constants versus hand tuning.** The speed limit comes from measured braking, so a new or reweighted robot only needs a re-calibration. The flip side is that the result is only as good as the measurements. If the robot is faster or slower in some direction than the calibration says, the controller is working from wrong numbers. An example: the robot ran a little faster at part power than the model predicted, and braking for that small overshoot made the robot brake and speed up again several times on a long move. PathMaker 2 now brakes only when slowing down for the target. The long-diagonal bench tests D1–D3 ([PATHING-BENCHMARK-PLAN.md](https://github.com/SergiosGit/Pathmaker-Coach/blob/master/docs/PATHING-BENCHMARK-PLAN.md), section 5.5) found that problem.
* **Stopping at every point.** A plain `to()` step stops, by design. A long move written as several `to()` steps slows down at each point; use pass-through steps for points the robot should not stop at.
* **Holonomic only.** Like Pedro, PathMaker 2 assumes a mecanum drivetrain that can translate and turn independently.
