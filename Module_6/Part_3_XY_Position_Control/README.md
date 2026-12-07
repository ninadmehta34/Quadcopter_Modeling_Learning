# Part 3: XY Position Control (Cascaded PD Quadcopter)

<img src="images/flight.gif" width="550">

I was given a Simulink model of a quadcopter that flies to an X, Y, altitude and yaw target, and nothing else: no script and no notes. I rebuilt it, one subsystem at a time, and checked each piece against the original before moving on. This README is my notes from that: what each block does, the math behind it, and the checks I ran.

**Model:** `Cascaded_PID_Quad_Control.slx` (built in MATLAB R2026b, Simulink + Aerospace Blockset)
**Test case:** X = 4 m, Y = 8 m, altitude = 10 m, yaw = 0

---

## How I went about it

I built it in stages.

| Stage | What I built | Check |
|---|---|---|
| 1 | 6DOF block + Environment (gravity, drag) | Free fall: z ≈ 4.9 m at 1 s, slightly under ½gt² because of drag |
| 2 | Mixer + Force and Torque, fed by hand | Hover gives Fz = −9.81 N; roll/pitch/yaw commands of 0.1 each give 0.2 N·m on their own axis only |
| 3 | Open loop with a small roll torque | τφ = 0.01 gives roll rate 0.1 rad/s and roll 0.25 rad at 5 s |
| 4 | Attitude loop (3 PDs) | Roll step settles at target, matches the predicted step response |
| 5 | Altitude loop | Settles at 10 m with no offset |
| 6 | XY loop with yaw rotation | X and Y settle at 4 and 8, same as the original |

---

## The model

<img src="images/model_top.png" width="900">

The full chain:

```
Commands (X, Y, altitude, yaw)
  → Position control: altitude PD → thrust;  XY PD → desired roll, pitch
  → Attitude control: 3 PDs → roll, pitch, yaw torques
  → Mixer: thrust + 3 torques → 4 rotor speeds
  → Force and Torque: rotor speeds → total force and moment
  → 6DOF (Quaternion) + Environment (gravity, drag) → state
  → state fed back to every controller
```

Frame is NED (north-east-down), so **up is negative** everywhere: altitude = −z, and upward thrust is negative.

---

## 1. Position control

### Altitude
The desired altitude is multiplied by −1 to get a desired z, then a PD acts on (z_desired − z) and outputs a thrust command T. There is no gravity term here; hover thrust is added later in the mixer.

### XY with yaw rotation

<img src="images/xy_control.png" width="800">

The earth-frame errors are rotated into the quad's heading frame, because roll and pitch act along the quad's own axes:

```
dx = X_desired − x
dy = Y_desired − y

e_bx = cos(ψ)·dx + sin(ψ)·dy      (error along the nose)
e_by = cos(ψ)·dy − sin(ψ)·dx      (error to the right)

roll_des  =  PD(e_by)
pitch_des =  PD(−e_bx)
```

Pitch has the minus sign because positive pitch is nose up, which tilts thrust backwards. To move forward the quad needs nose down.

The PD output goes straight in as an angle in radians, so g is folded into the gains. For small angles the vehicle gives ẍ ≈ g·θ, since tilting thrust T by θ gives a horizontal part T·sin θ and T ≈ mg at hover.

**Tilt limit.** Both XY PDs saturate at **±0.1 rad (≈ 5.7°)**. This is the only limit in the model. It caps horizontal acceleration at about g·tan(0.1) ≈ **0.98 m/s²**, so a big step is flown in three phases: tilt to the limit and accelerate, flip the tilt to brake, then settle. On the scope this shows as flat tops at about ±0.11 rad (0.1 plus the attitude loop's ~8% overshoot).

---

## 2. Attitude control

Three independent PDs (P = 1, D = 2, N = 100) act on (desired angle − measured Euler angle). The outputs are **torques**, not angles: a rotor can only make force, so the controller sets a moment and the angle follows.

```
angle error → PD → torque τ → mixer → moment M → 6DOF: I·ω̇ = M → angle
```

### Closed-loop math (roll; pitch and yaw are identical)

The mixer gives Mx = 2τφ (see Section 3) and the 6DOF gives Ix·φ̈ = Mx. With derivative on error:

```
Ix·φ̈ = 2·( Kp·(φd − φ) + Kd·(φ̇d − φ̇) )

φ̈ + (2Kd/Ix)·φ̇ + (2Kp/Ix)·φ = (2Kd/Ix)·φ̇d + (2Kp/Ix)·φd
```

Matching the left side to φ̈ + 2ζωn·φ̇ + ωn²·φ:

```
ωn = √(2Kp/Ix),    ζ = Kd / √(2Kp·Ix)
```

Transfer function:

```
Φ/Φd = (2Kd·s + 2Kp) / (Ix·s² + 2Kd·s + 2Kp)
```

With Kp = 1, Kd = 2, Ix = 1:

```
Φ/Φd = (4s + 2) / (s² + 4s + 2)

ωn = √2 ≈ 1.41,  ζ = √2 ≈ 1.41   (overdamped)
Poles: s = −2 ± √2 = −0.59, −3.41
Zero:  s = −0.5
DC gain = 1   → settles on target

Step response: φ(t)/φd = 1 + 0.207·e^(−0.59t) − 1.207·e^(−3.41t)
```

Even though ζ > 1, it overshoots by about **8%** (peak ≈ 1.08 at t ≈ 1.25 s). That comes from the zero at −0.5, which sits slower than both poles and is caused by the derivative acting on the error (the "derivative kick").

**Checks against the scope:**

| Test | Predicted | Scope |
|---|---|---|
| Roll step 0.087 rad, at t = 2 s | 1.063 × 0.087 = 0.0925 rad | 0.0924 rad ✓ |
| Yaw step 0.5 rad, at t = 2.4 s | 1.051 × 0.5 = 0.525 rad | 0.523 rad ✓ |

N = 100 puts the derivative filter pole at s = −100, about 30× faster than the loop, so it can be ignored here.

---

## 3. Mixer (Propeller Speed)

<img src="images/mixer.png" width="800">

The controllers ask for c = [T, τφ, τθ, τψ]. The mixer turns that into four rotor speeds.

```
F = −(m·g/4)·[1, 1, 1, 1] + M·c          (force per rotor)
ω = sign(F)·√|F|                          (rotor speed, since F = kT·ω|ω| with kT = 1)

M = 0.5 · [ 1  −1  −1  −1 ;
            1   1  −1   1 ;
            1   1   1  −1 ;
            1  −1   1   1 ]
```

- **First term:** hover feedforward. Each rotor carries a quarter of the weight: 1 × 9.81 / 4 = 2.4525 N, negative because up is negative. So the controllers output zero at hover.
- **Second term:** the correction. Each column of M is a push pattern on rotors 1–4: thrust `+ + + +`, roll `− + + −`, pitch `− − + +`, yaw `− + − +`.

**Where the 0.5 comes from.** The mixer is meant to undo the rotor-to-body map A (Section 4), so M = A⁻¹. For this layout the exact inverse uses 0.25. The model uses 0.5, so A·M = 2I and every command comes out doubled:

```
Fz = −m·g + 2T,   Mx = 2τφ,   My = 2τθ,   Mz = 2τψ
```

The hover term doesn't pass through M, so hover is still exact. The factor of 2 just acts like doubled gains, which is why it appears in ωn above.

### Worked examples (m = 1, kT = kQ = 1)

Each one goes mixer → signed square root → Force and Torque. I used these as the Stage 2 check.

| Case | c | M·c | F per rotor (1, 2, 3, 4) | Fz | Mx | My | Mz |
|---|---|---|---|---|---|---|---|
| Hover | [0, 0, 0, 0] | [0, 0, 0, 0] | −2.4525 each | −9.81 | 0 | 0 | 0 |
| Climb | [−0.5, 0, 0, 0] | [−0.25 ×4] | −2.7025 each | −10.81 | 0 | 0 | 0 |
| Roll | [0, 0.1, 0, 0] | [−0.05, +0.05, +0.05, −0.05] | −2.5025, −2.4025, −2.4025, −2.5025 | −9.81 | 0.2 | 0 | 0 |
| Pitch | [0, 0, 0.1, 0] | [−0.05, −0.05, +0.05, +0.05] | −2.5025, −2.5025, −2.4025, −2.4025 | −9.81 | 0 | 0.2 | 0 |
| Yaw | [0, 0, 0, 0.1] | [−0.05, +0.05, −0.05, +0.05] | −2.5025, −2.4025, −2.5025, −2.4025 | −9.81 | 0 | 0 | 0.2 |

Full calc for the roll row:

```
M·c   = 0.5·0.1·[−1, 1, 1, −1] = [−0.05, 0.05, 0.05, −0.05]
F     = −2.4525 + M·c         = [−2.5025, −2.4025, −2.4025, −2.5025]
ω     = −√|F|                 = [−1.5819, −1.5500, −1.5500, −1.5819]
F back = ω·|ω|                = [−2.5025, −2.4025, −2.4025, −2.5025]

Fz = −2.5025 − 2.4025 − 2.4025 − 2.5025 = −9.81
Mx = −F1 + F2 + F3 − F4 = 2.5025 − 2.4025 − 2.4025 + 2.5025 = 0.2 = 2τφ  ✓
My = −F1 − F2 + F3 + F4 = 2.5025 + 2.4025 − 2.4025 − 2.5025 = 0
Mz = ω1² − ω2² + ω3² − ω4² = 2.5025 − 2.4025 + 2.4025 − 2.5025 = 0
```

The left rotors (1, 4) push harder, so the left side rises: positive roll, right side down. In the climb case, the 6DOF sees −10.81 + 9.81 = −1.0 N, so z̈ = −1.0 m/s² (upwards) = 2T ✓.

Roll and pitch always pair one CW and one CCW rotor, so their reaction torques cancel and Mz = 0. Only the yaw command speeds up a same-spin pair (1 and 3).

---

## 4. Force and Torque

<img src="images/force_and_torque.png" width="800">

This is the rotor and airframe model, physics rather than control.

| Step | Block | Operation |
|---|---|---|
| 1 | Speed limiter | clip ω to [−300, 300] |
| 2 | Angular velocity squared | u = ω·\|ω\| (sign kept) |
| 3 | Propeller thrust | F = kp·u, kp = 1, placed on body z |
| 4 | Propeller geometry | r1 = (1, −1, 0.1), r2 = (1, 1, 0.1), r3 = (−1, 1, 0.1), r4 = (−1, −1, 0.1) |
| 5 | Mx,y = R × Fz | moment of each rotor = r × F |
| 6 | Propeller torque Mz | km·Σ sᵢ·uᵢ, s = [−1, 1, −1, 1] |
| 7 | Sum | total moment M = [Mx; My; Mz] |

Rotor layout is an **X frame**: 1 front-left, 2 front-right, 3 rear-right, 4 rear-left. Each rotor force is purely along z, so the cross product reduces to:

```
[x; y; 0.1] × [0; 0; F] = [ y·F ; −x·F ; 0 ]     (the 0.1 drops out)

Fz = F1 + F2 + F3 + F4
Mx = −F1 + F2 + F3 − F4
My = −F1 − F2 + F3 + F4
Mz = km·(−u1 + u2 − u3 + u4) = km·(ω1² − ω2² + ω3² − ω4²)    (since u = −ω² for upward thrust)
```

In matrix form [Fz; Mx; My; Mz] = A·F, and the mixer is (twice) its inverse. ω is negative for every rotor because it carries the sign of the force (up = negative); spin direction lives only in s.

---

## 5. 6DOF (Quaternion) and Environment

The 6DOF block takes the total body-frame force and moment and integrates them. Mass = 1 kg, inertia = eye(3), all initial conditions zero. Internally it keeps attitude as a quaternion (no gimbal lock) and outputs Euler angles, which the controllers use.

Environment adds two forces in the body frame:

```
gravity = DCM_be · [0; 0; m·g]       (earth "down" rotated into the body frame)
drag    = −0.005·|Vb|·Vb             (opposes motion, grows with speed²)
```

---

## Results

<img src="images/xyz_response.png" width="900">

Altitude settles at 10 m (z = −10) within about 2 s. At t = 5 s the X and Y steps start: pitch and roll go to the ±0.1 rad limit to accelerate, flip to brake, ring a little as they come off the limit, and X and Y settle at 4 and 8 by about 14 s. This matches the original model.



---

## Assumptions in the original model (kept as is)

- Perfect state feedback: no sensors, noise or estimator.
- No motor dynamics: rotor speed changes instantly.
- PD only, no integral term, so a constant disturbance or a mass mismatch leaves a steady offset.
- Mass is hard-wired to 1 kg in the mixer; kT = kQ = 1, so forces aren't in physical units.
- Inertia = eye(3), much larger than a real 1 kg quad (~10⁻² kg·m²).
- Rotor speed limit of ±300 never engages and allows reversed thrust.
- Controllers use Euler angles with no yaw wrapping.

## Things that tripped me up

- **Saturation defaults.** New Saturation blocks default to ±0.5. That clipped every rotor speed to the same value, so no moments could form. Setting the limits to ±300 (as in the original) fixed it.
- **Solver settings.** With the PD filter at N = 100 (0.01 s time constant), a coarser solver made the altitude loop chatter, and that showed up as a 0.5 m steady offset. Copying the original's solver settings fixed it.
- **Signs.** NED makes thrust negative, pitch needs a minus to move forward, and ω carries the force sign rather than the spin direction. Checking each block with hand calculations was the only way to keep these straight.

## How to run

Open `Cascaded_PID_Quad_Control.slx` and press Run. Targets are set in the Commands area on the left. To make the sim run fast, comment out the UAV Animation block (Ctrl+Shift+X).

---

## Credits

The original model comes from the MathWorks Teaching Resources curriculum module **Introduction to Quadcopter Modeling & Simulation** by **Pranav Lad and Dhruv Chandel**:
https://github.com/MathWorks-Teaching-Resources/Quadcopter-Modeling-Simulation/tree/release

This folder is my own rebuild of that model for learning. The structure and parameters follow the original; the notes, checks and calculations are mine.
