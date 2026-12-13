# Part 4: Trajectory Tracking and Attitude Loop Tuning

![Flown square path](figures/ref_square.gif)

Part 3 left me with a cascaded PID quadcopter validated against step inputs. A step command asks the vehicle to be five metres away *instantaneously* — the controller sees the whole error at once, saturates, and lurches. No real vehicle is flown that way.

This part moves the model from step testing to path following. Three changes, each one driven by a measurement from the run before it.

**Model:** `Cascaded_PID_Quad_Control_TrajTrack.slx` (MATLAB R2026b, Simulink + Aerospace Blockset)
**Test path:** climb to 10 m, fly a 10 m square, return over the start. Cruise 1.5 m/s.

> Part 3's model is left untouched at its validated gains — its README reports step responses measured at `Kd = 2`, which this part changes.

---

## 1. A reference generator

A path is geometry: a list of points with no time attached. A controller needs the opposite — one answer to *"where should I be right now"* at every solver step.

`genReference.m` bridges the two. Measure each leg (`vecnorm(diff(W),2,2)`), accumulate distance (`cumsum`), divide by cruise speed to get arrival times, `interp1` onto a fine uniform grid. The commanded position then creeps forward a fraction of a centimetre per step instead of teleporting. The Step and Constant command blocks were replaced with **From Workspace** blocks reading the generated tables.

![Reference path](figures/01_reference_path.png)

---

## 2. Baseline run — the tilt limit is binding

![Baseline scopes](figures/02_baseline_scopes.png)

`rpy` sits **flat-topped at ±0.105 rad for two to three seconds at a stretch**. That's the tell: the controller is demanding more tilt than it is allowed for most of every acceleration phase.

The ±0.1 rad saturation clamps the XY Control PD output before it reaches Attitude Control. Those are commanded angles, so the limit sets the lateral acceleration available:

```
a_max = g·tan(θ_max) = 9.81 · tan(0.100) = 0.98 m/s²
R_min = v² / a_max
```

| Cruise speed | R_min at ±0.1 rad | R_min at ±0.436 rad |
|---|---|---|
| 1.5 m/s | 2.3 m | 0.49 m |
| 3.0 m/s | 9.2 m | 1.97 m |
| 5.0 m/s | 25.5 m | 5.47 m |

Corner radii of 9–25 m at any useful speed. Fine for proving out the cascade with steps; useless for following a path.

![Baseline trajectory](figures/03_baseline_trajectory.png)

The consequence on the flown path: heavily rounded corners and ~1.3 m overshoot on a 10 m leg. **Saturation raised to ±0.436 rad (25°)** → 4.57 m/s².

---

## 3. Result — and the ringing it exposed

![Scopes after tilt limit](figures/04_tilt_scopes.png)

The flat tops are gone, and something else appeared. Peak tilt rose from ±0.105 to ±0.5 rad, body rates from ±0.7 to ±2.5 rad/s, with decaying oscillation lasting seconds after each corner.

**The saturation had been hiding it.** With the clip at ±0.1 rad the XY loop was always asking for more than it could get, so the attitude loop only ever received a gentle bounded demand, an accidental filter. Give the outer loop authority and each corner becomes a ~0.87 rad step, and an underdamped system hit with a step rings. The ringing was always in the dynamics. It had just never been excited.

![Trajectory after tilt limit](figures/05_tilt_trajectory.png)

Position tracking, meanwhile, improved exactly as intended: straight `Xe` ramps, overshoot down to ~0.3 m, square corners.

---

## 4. Measuring the damping

Two separate mechanisms. What triggers the ringing is the reference: a sharp 90° corner demands an instantaneous velocity reversal, i.e. infinite lateral acceleration, which nothing can track. What sets "how long it lasts" is the attitude loop's damping ratio. I went after damping first: it's a property of the vehicle and should be right regardless of how smooth the path is.

A second-order system ringing down follows `x(t) = A·e^(−ζωnt)·cos(ωdt + φ)`. Peaks one period apart sit in a fixed ratio that depends only on ζ — A and φ cancel, so the excitation never needs to be known.

Roll (`rpy:1`), burst starting at the corner at t ≈ 13.9 s:

```
x₁ = 0.428 rad  @ 13.90 s
x₉ = 0.008 rad  @ 18.90 s        n = 8 cycles

δ = (1/n)·ln(x₁/xₙ₊₁) = (1/8)·ln(53.5)  = 0.50
ζ = δ/√(4π² + δ²)     = 0.50/6.30       = 0.08
Td = 5.00/8 = 0.63 s  →  ωd = 10.05  →  ωn = 10.08 rad/s
```

Eight cycles rather than one adjacent pair, to average out the reading error on any single peak.

Sanity check against the recorded trace: `Mp = e^(−πζ/√(1−ζ²))` = 78% overshoot, `ts = 4/(ζωn)` = 4.96 s. Measured interval was 5.00 s, and the endpoints I read are a ratio of 1.9% — effectively the 2% settling criterion. Both match.

---

## 5. Prescribing the gain

For a PD acting on an inertia, with `e = θc − θ`:

```
J·θ̈ + Kd·θ̇ + Kp·θ = Kp·θc + Kd·θ̇c
s² + (Kd/J)·s + (Kp/J) = 0
```

Matched against `s² + 2ζωn·s + ωn²`:

```
ωn = √(Kp/J)          ζ = Kd / (2·√(Kp·J))
```

The useful consequence: **ωn is set by Kp alone, ζ is directly proportional to Kd.** The damping can be fixed without making the loop slower.

```
Kd_new/Kd_old = 0.70/0.08 = 8.75 ≈ 9      →      Kd: 2 → 18
Predicted: Mp = 5%, ts = 0.57 s
```

![Trajectory after Kd change](figures/07_kd_trajectory.png)

Clean straight legs, tidy corners, no wobble along the edges.

![Scopes after Kd change](figures/06_kd_scopes.png)

Each `rpy` burst is now a brief plateau at the limit followed by a ringlet dead inside ~1 s, against ~5 s before. Between corners the attitude traces sit flat at zero — previously the next corner arrived before the last ring had decayed, so the vehicle was never actually at rest. `Xe` tracking is unchanged, confirming the prediction that Kd alone doesn't slow the loop.

Kd should not go higher. The loop is already overdamped in isolation, and it only avoids feeling sluggish because the derivative-on-error zero at `−Kp/Kd` nearly cancels the slow real pole. Past here, more Kd stops helping.

---

## Results

| Metric | Baseline | After tilt limit | After Kd = 18 |
|---|---|---|---|
| Position overshoot (10 m leg) | 1.3 m | ~0.3 m | ~0.3 m |
| Attitude settling after corner | ~5 s | ~5 s | **~1 s** |
| Damping ratio ζ (roll) | 0.08 | 0.08 | ~0.5–0.7 |
| Peak body rate | ±0.7 rad/s | ±2.5 rad/s | ±18 rad/s * |
| Tilt saturation active | 2–3 s per leg | brief only | brief only |

## Next

The 90° corners in the reference demand an instantaneous velocity reversal — infinite lateral acceleration — which is what excites the attitude transients in the first place. Replacing the `interp1` parametrisation with a minimum-snap polynomial ramps velocity into and out of each corner instead:

![Minimum-snap trajectory](figures/min_snap.gif)


All damping work was done on roll. Pitch is identical — the airframe is symmetric so `Jxx ≈ Jyy`, both axes carry the same gains, and the two traces decay at visibly the same rate on every scope.

---

## Files

```
genReference_minpolytraj.m                            reference generator
Cascaded_PID_Quad_Control_TrajTrack.slx   model
figures/
```
