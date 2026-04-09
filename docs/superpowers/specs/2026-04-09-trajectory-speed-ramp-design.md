# Trajectory Speed Ramp Design

## Goal

When the planner is enabled after takeoff hover, the first published reference horizon can currently jump from near-zero vehicle speed to the trajectory's nominal speed, for example from hover to a circle trajectory configured at `5 m/s`. This produces a large initial tracking error and oscillation.

The goal is to keep the published reference on the exact same geometric trajectory while making the path speed rise continuously from zero to the nominal value over a fixed ramp duration.

## Constraints

- The geometric path must stay unchanged.
- The planner must not publish an initial speed step when `planner/start` arrives.
- The solution must be parameterized by a fixed ramp duration.
- The change must stay inside the planner side unless a controller-side change is required by evidence.
- Existing trajectory types must keep working: `circle`, `figure_eight`, `tilted_circle`, `tilted_figure_eight`.

## Root Cause

`trajectory_planner_node.py` anchors the path position to current odometry at `planner/start`, but it uses raw elapsed wall time as the path parameter immediately after startup. For trajectories whose analytic parameterization already has nonzero speed at `t = 0`, the first horizon therefore contains the nominal path speed instead of a continuous startup from hover.

This is a planner-side reference generation problem, not a PX4 topic, QoS, frame, or offboard mode problem.

## Recommended Approach

Apply time reparameterization inside the planner.

Instead of sampling the geometric path at raw elapsed time `t`, sample it at a virtual path time `tau(t)` with these properties:

- `tau(0) = 0`
- `d tau / dt (0) = 0`
- `d tau / dt (T) = 1`, where `T = planner.speed_ramp_time_s`
- `d2 tau / dt2 (0) = 0`
- `d2 tau / dt2 (T) = 0`
- `tau(t)` is monotonic
- For `t >= T`, the path advances at nominal speed

This preserves the exact geometric path because the existing path generators are still evaluated on their original parameter domain, but the planner advances along that domain gradually during the startup interval.

## Time Reparameterization

Let:

- `T = planner.speed_ramp_time_s`
- `u = clamp(t / T, 0, 1)`

For `0 <= t <= T`, use:

`tau(t) = T * (u^3 - 0.5 * u^4)`

For `t > T`, use:

`tau(t) = t - 0.5 * T`

This gives:

- `tau(0) = 0`
- `tau(T) = 0.5 * T`
- `d tau / dt = 3u^2 - 2u^3` on the ramp interval
- `d tau / dt (0) = 0`
- `d tau / dt (T) = 1`
- `d2 tau / dt2 = (6u - 6u^2) / T` on the ramp interval
- `d2 tau / dt2 (0) = d2 tau / dt2 (T) = 0`

Interpretation:

- The path starts from rest.
- Path speed rises smoothly to nominal speed over `T`.
- After the ramp, the planner follows the same trajectory at nominal timing, with a permanent path-time lag of `0.5 * T`.

That lag is acceptable because the requirement is smooth engagement onto the same geometric path, not exact phase matching to the previous analytic time origin.

## Parameter Changes

Add a new planner parameter:

- `planner.speed_ramp_time_s: 2.0`

Behavior:

- If `planner.speed_ramp_time_s <= 0`, bypass the ramp and keep the current behavior.
- The parameter applies after each `planner/start` event.

## Code Changes

Primary file:

- `scripts/trajectory_planner_node.py`

Planned changes:

1. Declare and load `planner.speed_ramp_time_s`.
2. Add a helper such as `_path_time_parameter(elapsed_s: float) -> float`.
3. In `timer_callback()`, replace direct sampling based on raw `elapsed_s + k * horizon_dt` with:
   - compute future wall times in the horizon
   - convert each one to `tau_k`
   - sample the trajectory generator at `tau_k`
4. Keep all existing geometry generation code unchanged.

Configuration file:

- `config/planner.yaml`

Planned changes:

- Add `planner.speed_ramp_time_s` with default value `2.0` and comment describing fixed-duration speed ramp behavior.

Documentation file:

- `README.md`

Planned changes:

- Document that the planner now performs a fixed-duration smooth speed ramp after `planner/start`.

## Testing Strategy

Follow test-first implementation.

The critical tests are:

1. Ramp boundary conditions
   - `tau(0) == 0`
   - `d tau / dt` is approximately `0` at startup
   - `tau(T) == 0.5 * T`
   - `d tau / dt` is approximately `1` at the end of the ramp

2. Continuity
   - `tau(t)` is continuous at `t = T`
   - the first derivative is continuous at `t = T`

3. Monotonicity
   - `tau(t)` never decreases over the sampled horizon

4. Planner behavior on startup
   - For a trajectory whose nominal initial speed is nonzero, the startup horizon's first point stays on the same path geometry but has near-zero speed compared with the old implementation.

5. Ramp bypass behavior
   - With `planner.speed_ramp_time_s <= 0`, behavior matches the current direct-timing implementation.

Implementation should prefer extracting the ramp mapping into a small pure function that can be tested directly.

## Risks and Non-Goals

Risks:

- The ramp reduces early path progress, so the vehicle will intentionally lag the nominal phase during startup.
- If the configured ramp time is too long, the vehicle may appear sluggish during engagement.

Non-goals:

- Changing controller weights
- Adding controller-side velocity limiting
- Changing PX4 interface topics
- Changing path geometry definitions

## Rollout

Default rollout uses:

- `planner.speed_ramp_time_s = 2.0`

If field testing shows startup is still aggressive, increase the ramp duration. If startup is too slow, decrease it. The change is intended to be tunable without solver regeneration because it only changes runtime planner timing.
