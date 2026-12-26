# Two-Tank Level Control: Simulink, PLC and AI

An end-to-end control and automation project built around one nonlinear plant, a two-tank liquid level system. The same system is modeled and controlled in Simulink, implemented on a Siemens PLC, connected through industrial communication to SCADA/HMI, and extended with machine-learning-based anomaly detection.

**Control objective:** regulate the water level in Tank 2 by manipulating the pump that feeds Tank 1.

## Highlights

- Nonlinear plant built from first principles (mass balance and Bernoulli outflow), not a fitted transfer function.
- Linearized at an operating point; the resulting model is checked against hand calculation.
- PID designed against explicit specs using root locus, then verified with stability margins and on the nonlinear model with a saturating, lagged pump.
- Open-loop settling is about 790 s. The PID meets 0% overshoot and 275 s settling on the linear model.
- Actuator saturation (integrator windup, fixed with clamping anti-windup) and a 25% extra-outflow disturbance are tested on the nonlinear model.

| Phase | Folder | Status |
|---|---|---|
| 1. Modeling and control design (MATLAB/Simulink) | `01-simulink-modeling/` | Complete |
| 2. PLC implementation (TIA Portal + PLCSIM) | `02-plc-tia-portal/` | Planned |
| 3. SCADA/HMI and communication (Modbus, OPC-UA, MQTT) | `03-scada-communication/` | Planned |
| 4. AI layer (anomaly detection, system identification) | `04-ai-anomaly-detection/` | Planned |
| 5. Integrated final project | `05-final-project/` | Planned |

Dated history lives in [`docs/progress-log.md`](docs/progress-log.md). Open work is tracked in the repository's Issues.

## Repository structure

```
two-tank-control-plc-ai/
├── 01-simulink-modeling/
│   ├── TankModel.slx          nonlinear plant + closed-loop PID model
│   ├── params.m               physical parameters, operating point, PID values
│   ├── linearize_tanks.m      linearization at the operating point
│   ├── design_controller.m    P, PI and PID design on the linear plant
│   ├── stability.m            margins, gain sweep, pump-lag sensitivity
│   ├── sys_lin.mat            saved linearized model
│   └── figures/
├── 02-plc-tia-portal/
│   └── figures/
├── 03-scada-communication/
├── 04-ai-anomaly-detection/
├── 05-final-project/
├── docs/
│   └── progress-log.md
└── README.md
```

## Getting started

Requires MATLAB, Simulink and Simulink Control Design.

1. Open MATLAB in `01-simulink-modeling/`.
2. Run `params.m` to load parameters.
3. Open `TankModel.slx` to simulate the nonlinear plant and closed loop.
4. Run `linearize_tanks.m` to regenerate `sys_lin.mat`, then `design_controller.m` and `stability.m` for the control analysis.

---

## The system

```
Pump -> Qin -> [Tank 1, h1] -> Q1 (valve 1) -> [Tank 2, h2] -> Q2 (valve 2) -> drain
                                                  ^
                                            level sensor (h2)
```

Cascade configuration: Tank 1 drains one-way into Tank 2, which drains to atmosphere. Tank 2's level does not affect Tank 1.

# Phase 1: Modeling and control design

### Plant model

Mass balance:

```
A1 * dh1/dt = Qin - Q1
A2 * dh2/dt = Q1 - Q2
```

Bernoulli outflow, the source of the nonlinearity:

```
Q1 = k1 * sqrt(h1),   k1 = Cd1 * a1 * sqrt(2g)
Q2 = k2 * sqrt(h2),   k2 = Cd2 * a2 * sqrt(2g)
```

Each tank is a Simulink subsystem (Sum, 1/A gain, Integrator, Sqrt, Gain, with the outflow fed back to the Sum). Tank 1's outflow is Tank 2's inflow. All constants come from `params.m`.

**Actuator path.** The controller produces a flow command. It is divided by `k_pump` to give a voltage, limited to 0 to 10 V (as a PLC analog output would be), multiplied by `k_pump` to give flow, and passed through a first-order pump lag (tau = 2 s) into Tank 1. The model uses a maximum solver step of 1 s, because the fast pump lag and the slow tanks otherwise produce numerical ripples.

| Parameter | Symbol | Value |
|---|---|---|
| Tank cross-section | A1, A2 | 0.02 m^2 |
| Valve orifice area | a1, a2 | 0.5e-4 m^2 |
| Discharge coefficient | Cd1, Cd2 | 0.6 |
| Lumped outflow coefficient | k1, k2 | 1.3288e-4 |
| Pump max flow | Qmax | 9e-5 m^3/s |
| Pump voltage range | Vmax | 10 V |
| Pump time constant | tau_pump | 2 s |

The model was validated by checking steady states against hand-calculated values: with unit constants, and with the realistic parameters, where both tanks settle at 0.2 m in about 1200 s.

### Operating point

| Quantity | Value |
|---|---|
| Tank 2 level (target) | 0.20 m |
| Tank 1 level | 0.20 m (equal because k1 = k2) |
| Pump flow Qin* | 5.94e-5 m^3/s |
| Equivalent pump voltage | 6.60 V (0 to 10 V range) |

### Linearization

Linearized at the operating point with `linio` and `linearize`. States are deviations `[dh1; dh2]`, the input is the deviation in pump flow, the output is `dh2`.

```
A = [ -0.007428        0
       0.007428  -0.007428 ]
B = [ 50; 0 ]    C = [ 0  1 ]    D = 0
```

- Each nonzero A entry is `k / (2*sqrt(h*) * A)`, the slope of the sqrt curve at the operating point divided by the tank area.
- A(1,2) = 0 reflects the one-way cascade. B(1) = 1/A1.
- Resulting transfer function: `G(s) = 0.3714 / (s + 0.007428)^2`. It is two identical first-order lags (about 135 s each) with DC gain 6731, and no integrator.
- Poles and DC gain match hand calculation.
- The model is valid for small deviations around 0.2 m and degrades far from it, for example near empty where the sqrt curve is much steeper.

### Controller design

**Specification (Tank 2 level)**

| Spec | Target |
|---|---|
| Steady-state error | 0 |
| Overshoot | <= 10% |
| Settling time (2%) | <= 400 s |
| Pump command | within 0 to Qmax |

**Results on the linear plant (unit step)**

| Controller | Overshoot | Settling time | Final value |
|---|---|---|---|
| P (K = 2.8e-4) | 10.0% | n/a | 0.651 (35% steady-state error) |
| PI (Kp = 0.000186, Ki = 0.005 * Kp) | 6.0% | 636 s | 1.000 |
| PID (K = 0.03) | 0% | 275 s | 1.000 |

![P, PI and PID step responses on the linear plant](01-simulink-modeling/figures/p_pi_pid_step.png)

*Unit step on the linear plant. P settles at the wrong value, PI removes the error but is slow, PID is fastest with no overshoot.*

**Why each step was needed**

- On the root locus the double plant pole splits vertically, so its real part stays at -0.0074 for any gain. A P controller can therefore never be faster than the plant, and since the plant has no integrator it always leaves steady-state error.
- PI removes the steady-state error but stays limited to roughly open-loop speed.
- PID places its two zeros on the plant's double pole (pole-zero cancellation) and adds a derivative filter at 0.05 rad/s. Closed-loop poles land at -0.0168 and -0.0333, both real, which meets all three specs.
- Equivalent standard-form gains: Kp = 4.13e-4, Ki = 1.66e-6, Kd = 2.17e-2, so Ti is about 249 s and Td about 53 s. These are in flow-per-metre units and must be rescaled for the PLC.

### Stability margins

For the PID at K = 0.03 with an ideal pump: phase margin 77.7 deg at 0.0109 rad/s, gain margin infinite (`stability.m`). The loop is then an integrator plus one lag, whose phase never reaches -180 deg.

![Bode plot with margins, ideal pump](01-simulink-modeling/figures/pid_bode_margins.png)

*Open loop, ideal pump: phase margin 77.7 deg, gain margin infinite.*

With the 2 s pump lag included: phase margin 76.5 deg, gain margin 49.4 (about 34 dB) at 0.158 rad/s. The lag is about 70 times faster than the tanks, so it barely costs phase margin, but it makes the gain margin finite. The large phase margin explains the 0% overshoot on the linear model (the nonlinear model shows a small overshoot, see below).

![Bode plot with margins, 2 s pump lag](01-simulink-modeling/figures/bode_margins_pid_with_pump_lag.png)

*Open loop with the 2 s pump lag: phase margin 76.5 deg, gain margin 49.4 at 0.158 rad/s.*

Raising the gain shrinks the phase margin and overshoot appears (linear model):

| K | Phase margin | Overshoot |
|---|---|---|
| 0.03 | 77.7 deg | 0% |
| 0.1 | 57.8 deg | 10.7% |
| 1 | 20.8 deg | 55.5% |

Sensitivity to pump lag (PID at K = 0.03):

| Pump time constant | Phase margin | Gain margin |
|---|---|---|
| none | 77.7 deg | infinite |
| 2 s | 76.5 deg | 49.4 |
| 20 s | 65.9 deg | 8.97 |

A slower actuator costs little phase margin (measured at the loop crossover, 0.011 rad/s) but a lot of gain margin, because it pulls the phase crossover down to lower frequencies where the loop gain is higher. The design remains well inside the usual limits (gain margin > 2, phase margin > 45 deg) even with a pump 10 times slower than assumed.

### Validation on the nonlinear model

The PID (Simulink PID block: parallel form, filtered derivative, output limits matching the pump range, clamping anti-windup) is closed around `TankModel.slx`. The operating-flow offset `Qin_ss` is added to the controller output, and the flow command passes through the actuator path described above.

| Setpoint step | Behavior |
|---|---|
| 0.20 to 0.22 m (2 cm) | Settles in about 246 s after the step (2% band), close to the 275 s predicted by the linear design. The pump stays inside its limit. |
| 0.20 to 0.25 m (5 cm) | The pump saturates at 10 V for about 35 s, then settles near 7.4 V (hand calculation: 7.38 V). With clamping anti-windup the level settles about 375 s after the step. Measured overshoot is 2.4% (peak 0.2512 m, run with a slower 20 s pump lag). Without anti-windup (earlier Transfer Fcn controller) the same step took about 650 s and overshot by 6%. |

![2 cm setpoint step on the nonlinear model](01-simulink-modeling/figures/nonlinear_pid_step_to_0.22m.png)

*0.20 to 0.22 m step at t = 100 s. Time in seconds, level in metres.*

| Without anti-windup | With clamping anti-windup |
|---|---|
| ![5 cm step, no anti-windup](01-simulink-modeling/figures/nonlinear_pid_step_to_0.25m.png) | ![5 cm step, clamping](01-simulink-modeling/figures/nonlinear_pid_step_to_0.25m_with_anti_windup.png) |

*5 cm step at t = 100 s. Without anti-windup the pump saturates and the integrator winds up (6% overshoot, about 650 s). With clamping the response settles in about 375 s.*

![Pump flow command versus flow with pump lag, 5 cm step](01-simulink-modeling/figures/pump_flow_command_vs_lag_5cm_step.png)

*Pump flow command (saturated at 9e-5 m^3/s) and delivered flow through the 2 s pump lag.*

The small overshoot on the large step arises because the pole-zero cancellation is exact only at the 0.2 m operating point, and the plant is slightly slower near 0.25 m. It stays inside the 10% spec.

**Disturbance rejection** (run with the ideal pump, before the pump chain and lag were added). An extra outflow valve on Tank 2 (25% of valve 2's coefficient, `kd_extra` in `params.m`) opens at t = 600 s while the setpoint is held at 0.2 m. Tank 2 dips by 31 mm (to 0.1687 m) and returns to the 2% band after about 496 s. The integrator raises the pump flow to 7.43e-5 m^3/s, matching the hand-calculated sum of both outflows, and Tank 1 settles near 0.31 m (calculated 0.3125 m; a linearized model would predict 0.300 m). The pump does not saturate. Recovery is slower than setpoint tracking (about 246 s) because the disturbance enters downstream of the pole-zero cancellation, so the plant's slow pole (135 s time constant) appears in the response. The plant poles moved to about -0.0059 and -0.0093 at the new operating point, yet the controller still recovered, consistent with the large phase margin.

![Tank levels during the disturbance test](01-simulink-modeling/figures/Tank_levels_at_disturbance.png)

![Pump flow during the disturbance test](01-simulink-modeling/figures/pump_flow_at_disturbance.png)

*Extra outflow valve opens at t = 600 s. Tank 2 dips by 31 mm and recovers, Tank 1 rises to about 0.31 m, and the pump flow settles at 7.43e-5 m^3/s.*

## Assumptions and known limitations

- Ideal level sensor (no noise or delay). The pump is modeled as a first-order lag (tau = 2 s) with no dead zone or nonlinearity.
- Identical tanks and valves. Asymmetric valves would split the two poles.
- Physical level limits (empty and overflow) are not enforced in the integrators.
- The PID relies on pole-zero cancellation at the 0.2 m operating point. Large setpoint steps leave a small overshoot (2.4% for 5 cm), and behavior at operating points far from 0.2 m has not been tested.
- Disturbance recovery (about 496 s) is slower than setpoint tracking because the PID cancels the plant's slow poles, which a disturbance at Tank 2 bypasses. A design that does not rely on cancellation would recover faster.
- The disturbance test was run with an ideal pump and has not been repeated with the pump lag.

## Tools

MATLAB / Simulink and Simulink Control Design. Siemens TIA Portal with PLCSIM and Python are planned for later phases.



# Phase 2: PLC implementation (TIA Portal + PLCSIM)


The plant is implemented as a function block (`FB_TwoTank`, SCL) on a
simulated S7-1511 (firmware V2.9). It is called from a cyclic interrupt
OB (OB30, 100 ms) so the Euler integration step matches the real step.
The block contains a first-order pump lag (tau = 2 s) and two tanks with
Bernoulli outflow, using the same parameters as the Simulink model.

Open-loop check: a 7.0 V pump command settles both levels at 0.2248 m,
matching the hand calculation (6.3e-5 / 1.3288e-4)^2.

The controller is a PID_Compact technology object (PID_Level) called in the
same 100 ms cyclic interrupt as the plant. The Simulink gains are converted
to the ISA form used by Siemens: Kp = 459 %/m (percent of pump range per
metre), Ti = 249 s, Td = 53 s, derivative filter time constant 20 s.
The loop starts in manual mode at 66.03 % (the operating point) and
switches to automatic with bumpless transfer.

2 cm setpoint step (0.20 to 0.22 m), measured with a CPU trace:
settling time 243 s (2 % band), overshoot 0.55 %, pump output peak about
99.6 %, final output 69.25 % (hand calculation 69.25 %). The Simulink
result for the same step is 246 s.

5 cm setpoint step (0.20 to 0.25 m), measured with a CPU trace in PLCSIM
Advanced (PLC time): the pump saturates for about 27 s, then the level
settles within 1 mm (2 % band) after 300 s with 1.36 % overshoot. The
built-in anti-windup of PID_Compact handles the saturation without a
large overshoot. Both step tests meet the design specification
(overshoot at most 10 %, settling at most 400 s, pump within range).

At start-up, OB30 holds PID_Level in manual mode at the operating point
(66.03 %) for 10 s of PLC time, acknowledges the start-up sampling-time
error with a one-cycle ErrorAck, and then releases the loop to
automatic. No operator action is needed after a CPU start. The start-up
variables are deliberately non-retentive, so the sequence runs again
after every restart.

Asymmetric valves: valve 2 has 75 % of the orifice area of valve 1, so the
plant has two different poles (-0.0056 and -0.0099 rad/s at 0.2 m). The
PID zeros are placed one on each pole. Converted to PID_Compact:
Kp = 479.1 %/m, Ti = 260.5 s, Td = 49.6 s, derivative delay coefficient
0.40. The operating pump output is 49.5 %.

5 cm setpoint step (0.20 to 0.25 m), PLCSIM Advanced, PLC time:
settling 217 s (1 mm band), overshoot 0.79 %. The Simulink model gives
193 s and 1.05 % for the same step.

A second controller instance (PID_Level_A) was tuned with the PID_Compact
fine-tuning relay test on the asymmetric plant. The block chose Kp = 17094.6
%/m, Ti = 36.1 s, Td = 9.17 s, derivative delay coefficient 0.1, proportional
weighting 0.25 and derivative weighting 0. Only one instance drives the pump;
the other is held in manual and tracks the output, so switching with the
Bool use_A is bumpless.

5 cm step (0.20 to 0.25 m), PLCSIM Advanced, PLC time, 1 mm band:
model-based design: 217 s, 0.79 % overshoot;
auto-tuned design: 119 s, 1.67 % overshoot. The auto-tuned loop is faster
but drives the pump between its limits and swings Tank 1 by several centimetres.