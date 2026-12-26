# PID Speed Control of a DC Motor

**Student:** Omar Almoalmi  
**Course:** Control Theory

## 1. Project Overview

This project focuses on modeling and speed control of an armature-controlled DC motor using a filtered PID controller.

The controller is designed using the **root-locus method** and evaluated through MATLAB simulations, including step response, Bode analysis, disturbance rejection, and actuator saturation.

## 2. DC Motor Parameters

| Parameter | Symbol | Value | Unit |
|---|---|---:|---|
| Armature resistance | R | 1.0 | Ω |
| Armature inductance | L | 0.5 | H |
| Torque constant | Kt | 0.01 | N·m/A |
| Back-EMF constant | Ke | 0.01 | V·s/rad |
| Rotor inertia | J | 0.01 | kg·m² |
| Viscous friction | B | 0.1 | N·m·s/rad |

## 3. PID Controller Design

The controller gains are:

| Parameter | Value |
|---|---:|
| Proportional gain (Kp) | 45.3198 |
| Integral gain (Ki) | 159.9521 |
| Derivative gain (Kd) | 2.6659 |
| Derivative filter (N) | 100 |

The controller uses derivative action on the measured output to reduce derivative kick.

## 4. Design Requirements and Results

| Design requirement | Target | Result |
|---|---:|---:|
| Maximum overshoot | ≤ 30% | 21.53% |
| Damping ratio | 0.60–0.80 | 0.716 |
| Steady-state error | ≤ 5% | Approximately 0% |
| Actuator voltage | 0–24 V | Simulated |

## 5. Simulation and Analysis

The project includes:

- DC motor mathematical modeling and state-space representation.
- Root-locus controller design.
- Bode plot and stability-margin analysis.
- Closed-loop step-response analysis.
- Load-torque disturbance rejection.
- Saturation and anti-windup comparison.
- Comparison with MATLAB `pidtune`.
- Forward-Euler verification against `ode45`.

## 6. MATLAB Files

| File | Description |
|---|---|
| `dc_motor_model.m` | DC motor mathematical model |
| `plot_root_locus.m` | Root-locus analysis |
| `plot_bode_margins.m` | Bode analysis |
| `linear_step_response.m` | Step response and performance metrics |
| `step_comparison.m` | Step-response comparison |
| `saturation_comparison.m` | Actuator saturation |
| `disturbance_rejection.m` | Load disturbance simulation |
| `pidtuner_comparison.m` | PID tuning comparison |
| `compare_3subplot.m` | Current, speed, and voltage comparison |
| `forward_euler_exercise.m` | Numerical integration comparison |

## 7. Software

**MATLAB** with Control System Toolbox.

## 8. Conclusion

The filtered PID controller achieves the specified speed-control performance in the linear simulation. Additional simulations evaluate its stability, disturbance rejection, and behavior under actuator voltage limitations.
