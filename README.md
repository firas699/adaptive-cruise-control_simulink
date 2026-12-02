# Cruise Control with Adaptive Cruise Control (ACC) – MATLAB/Simulink

A MATLAB/Simulink model of a **vehicle cruise control with car-following (ACC)**.
The ego vehicle holds a set speed of **33.33 m/s (120 km/h)**. When it comes closer than the
desired distance to a vehicle driving ahead, it switches to ACC mode and adapts its speed to
keep the gap.

The model was created by Firas Ben Fraj and
Kevin Mehr.

![Block diagram of the cruise control with ACC](images/block_diagram.svg)

## Contents

| File | Description |
|---|---|
| [`Parameter.m`](Parameter.m) | Vehicle, environment and ACC parameters; transfer functions, optional pole-zero maps and Bode diagrams (`plots` switch). |
| [`Start.m`](Start.m) | Start script: changes into the project folder, clears the workspace, loads the parameters, opens and simulates the model. |
| [`Modell.slx`](Modell.slx) | Simulink model (created with MATLAB **R2022b**). |
| [`images/`](images) | Figures used in this README (block diagram, Scope1 result). |

## Model description

Subsystems in `Modell.slx` (German block names in brackets):

| Subsystem | What it does |
|---|---|
| **Set speed** (`Sollgeschwindigkeit`) | Constant `v = 33.33 m/s`. |
| **PID Controller** | Speed controller, parameters P = 0, I ≈ 5.516, D ≈ 0.939, filter N ≈ 4.492. Output: motor voltage `Uind`. |
| **Motor torque** (`Motordrehmoment`) | DC motor: dM/dt = (K2/L)·Uind − (R/L)·M − (K1·K2·i/(L·r))·v |
| **Vehicle dynamics** (`Geschwindigkeitsregelung`) | Drive force M·i·η/r minus the resistance forces F_St, divided by the mass m. The acceleration is limited to ±4 m/s² by a 1-D lookup table (linear in between) and integrated to the speed `v_cruise`. A manual switch turns the disturbance forces on/off. |
| **Disturbances** (`Störgrößen`) | Sum of the driving resistances F_St (see below). The road slope comes either from a slope profile (Signal Builder) or from the constant `alpha`, selected by a manual switch. |
| **Target vehicle** (`vziel`) | Speed profile of the vehicle ahead (Signal Builder). |
| **Distance** (`Abstand`) | Relative distance x_rel = ∫v_target dt − ∫v dt. The target vehicle integrator starts at `dsoll`, so the vehicle ahead starts 50 m in front. Outputs `x_rel − dsoll` and `x_rel`. |
| **ACC** | Commanded acceleration a = (x_rel − dsoll)/taud + (v_target − v), limited to ±4 m/s² by a 1-D lookup table (linear in between), integrated to `v_ACC` and limited to ±33.33 m/s by a second lookup table. |
| **Mode selector** (`v`) | Switch with threshold `dsoll`: if x_rel ≥ dsoll the cruise control speed is used, otherwise the ACC speed. A transport delay of 0.15 s follows. The result is the ego speed `v`, which is fed back to all subsystems. |
| **Scope1** | Shows x_rel, v, v_target and the set speed. |

### Driving resistances (`Störgrößen`)

| Force | Formula in the model |
|---|---|
| Air drag FL | 0.5 · 1.25 · cw · A · v² |
| Rolling resistance FR | m · g · ir |
| Slope force FS | m · g · α (α in rad, small-angle approximation) |
| Additional inertia of rotating parts FB | (λ − 1) · m · dv/dt (the translational part m is already in the vehicle dynamics, so the total effective mass is λ·m) |
| **Total F_St** | FL + FR + FS + FB |

### Parameters (`Parameter.m`)

| Symbol | Value | Meaning |
|---|---|---|
| `v` | 33.33 m/s | Set speed (120 km/h) |
| `lambda` | 1.3 | Rotating mass factor |
| `cw` | 0.3 | Drag coefficient |
| `m` | 1700 kg | Vehicle mass |
| `L` | 0.001 H | Motor inductance |
| `R` | 0.0556 Ω | Motor resistance |
| `A` | 2.2 m² | Frontal area |
| `i` | 9 | Total drivetrain ratio |
| `r` | 0.3 m | Tyre radius |
| `K1`, `K2` | 0.5, 0.4 | Motor constants |
| `n` | 0.8 | Efficiency η |
| `ir` | 0.015 | Rolling resistance coefficient |
| `alpha` | 6° | Road slope |
| `g` | 9.81 m/s² | Gravitational acceleration |
| `taud` | 5 s | ACC time constant |
| `dsoll` | 50 m | Desired distance to the vehicle ahead |

The simulation runs for **120 s** with the `ode45` solver. The relative distance starts at
x_rel = `dsoll` = 50 m, so the model begins in cruise control mode. The ego vehicle starts
at rest (v = 0 m/s) and accelerates with the limit of 4 m/s².

### Analysis in `Parameter.m`

- Plant: `G = K2·n·i / (L·m·r·s² + R·r·m·s + K1·K2·i²/r)`, discretised with `c2d(G, 0.1)`
- Open loop (K = 1): `G0 = K·K2·i·n / (s·(s + 53.6))`, discretised with `c2d(G0, 0.1)`
- Figures 1–2: pole-zero maps of `G` and `Gz`
- Figures 3–4: Bode diagrams of `G0` and `G0z`
- The figures are only drawn if `plots = true` is set at the top of `Parameter.m` (default: `false`, so that no figures open at every simulation start).

## Requirements

- MATLAB and Simulink **R2022b** or newer
- Control System Toolbox (`tf`, `c2d`, `pzmap`, `bode`)

## Usage

The model reads all its parameters from the MATLAB base workspace. If `Parameter.m` has not
been run first, Simulink reports errors such as *Unrecognized function or variable 'lambda'*
(or `v`, `taud`, `dsoll`, `n`, `K2`).

**Quick start (also works in MATLAB Online):**

1. Put `Modell.slx`, `Parameter.m` and `Start.m` into one folder.
2. Open that folder in MATLAB (in MATLAB Online: double-click the folder in the *Files* panel, or `cd` into it).
3. Run:
   ```matlab
   Start
   ```
   `Start.m` changes into its own folder, clears the workspace (so that old variables such as
   `i` or `m` cannot collide with the model parameters), runs `Parameter`, opens `Modell`
   and simulates it.

**Manual start:**

```matlab
Parameter
open_system('Modell')
sim('Modell')
```

Then double-click **Scope1** to compare the ego speed, the target vehicle speed and the distance.

Optional: to load the parameters automatically, enter `Parameter` under
*Modeling → Model Settings → Model Properties → Callbacks → InitFcn*.

## Simulation result

![Scope1: distance and speeds over 120 s](images/scope1_result.png)

What the scope shows (120 s, speed in m/s, distance in m):

- **0–12 s:** the ego vehicle accelerates from rest at the 4 m/s² limit. The speed overshoots the
  set speed (peak ≈ 46 m/s) and settles at 33.33 m/s after about 20 s, while the distance to the vehicle ahead grows.
- **20–46 s:** the vehicle ahead slows down to ≈ 22 m/s. The distance shrinks and falls below
  `dsoll`, but the ego speed stays at 33.33 m/s until about 46 s, so the distance becomes negative
  (the model does not stop at x_rel = 0).
- **From ≈ 47 s:** ACC takes over, the ego vehicle brakes and follows the target; the distance
  converges to `dsoll` = 50 m.
- **≈ 87.5 s and ≈ 98 s:** short speed spikes occur, and the distance drops by about 20–25 m each time.

## Known limitations

These points are observations from the simulation, not intended behaviour:

- **Late ACC reaction.** The ACC speed `v_ACC` is integrated continuously, also while the cruise
  control is active, and it is limited to 33.33 m/s. A likely consequence is that it needs a long time to
  leave this limit once the gap becomes too small (similar to integrator windup), so the ego vehicle brakes late.
- **Negative distance.** The model has no collision handling, so x_rel can become negative (≈ 38–54 s).
- **Speed spikes.** At the mode switch (x_rel crossing `dsoll`) the speed `v` shows short spikes
  above 100 m/s; since the distance is the integral of the speeds, they appear as steps in x_rel.
  The exact cause has not been analysed yet.
- **Start-up overshoot.** The PID controller (P = 0) overshoots the set speed at start.

## License

This project is licensed under the [MIT License](LICENSE).
