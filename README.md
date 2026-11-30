# Cruise Control with Adaptive Cruise Control (ACC) – MATLAB/Simulink

A MATLAB/Simulink model of a **vehicle cruise control with car-following (ACC)**.
The ego vehicle holds a set speed of **33.33 m/s (120 km/h)**. When it comes closer than the
desired distance to a vehicle driving ahead, it switches to ACC mode and adapts its speed to
keep the gap.

The model was created in the *FuA lab* (control engineering modelling) by Firas Ben Fraj and
Kevin Mehr.

![Block diagram of the cruise control with ACC](images/block_diagram.svg)

## Contents

| File | Description |
|---|---|
| [`Parameter.m`](Parameter.m) | Vehicle, environment and ACC parameters; transfer functions, pole-zero maps and Bode diagrams. |
| [`Modell.slx`](Modell.slx) | Simulink model (created with MATLAB **R2022b**). |
| [`images/`](images) | Figures used in this README. |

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
x_rel = `dsoll` = 50 m, so the model begins in cruise control mode.

### Analysis in `Parameter.m`

- Plant: `G = K2·n·i / (L·m·r·s² + R·r·m·s + K1·K2·i²/r)`, discretised with `c2d(G, 0.1)`
- Open loop (K = 1): `G0 = K·K2·i·n / (s·(s + 53.6))`, discretised with `c2d(G0, 0.1)`
- Figures 1–2: pole-zero maps of `G` and `Gz`
- Figures 3–4: Bode diagrams of `G0` and `G0z`

## Requirements

- MATLAB and Simulink **R2022b** or newer
- Control System Toolbox (`tf`, `c2d`, `pzmap`, `bode`)

## Usage

1. Open MATLAB and change into this folder.
2. Run the parameter script so that all variables exist in the workspace:
   ```matlab
   Parameter
   ```
3. Open the model and start the simulation:
   ```matlab
   open_system('Modell')
   sim('Modell')
   ```
4. Double-click **Scope1** to compare the ego speed, the target vehicle speed and the distance.

## License

This project is licensed under the [MIT License](LICENSE).
